#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_array.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"

#include "wayp_plan_tools/common.hpp"

using namespace std::chrono_literals;
using std::placeholders::_1;

class StanleyControl : public rclcpp::Node
{
public:
  StanleyControl() : Node("stanley_control_node")
  {
    waypoint_topic_ = this->declare_parameter<std::string>(
      "waypoint_topic", "targetpoints");
    cmd_topic_ = this->declare_parameter<std::string>(
      "cmd_topic", "/model/vehicle_blue/cmd_vel");
    wheelbase_ = this->declare_parameter<double>("wheelbase", 1.0);
    heading_gain_ = this->declare_parameter<double>("heading_err_gain", 1.0);
    cross_track_gain_ = this->declare_parameter<double>(
      "cross_track_err_gain", 1.0);
    pursuit_gain_ = this->declare_parameter<double>("pursuit_gain", 0.0);
    speed_softening_ = this->declare_parameter<double>("speed_softening", 0.5);
    max_linear_velocity_ = this->declare_parameter<double>(
      "max_linear_velocity", 1.0);
    max_steering_angle_ = this->declare_parameter<double>(
      "max_steering_angle", 0.5);
    max_angular_velocity_ = this->declare_parameter<double>(
      "max_angular_velocity", 1.0);

    command_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(
      cmd_topic_, 10);
    reinit_pub_ = this->create_publisher<std_msgs::msg::Bool>(
      "control_reinit", 10);
    cross_track_debug_pub_ = this->create_publisher<std_msgs::msg::Float32>(
      "debug_cross_track_err", 10);
    heading_debug_pub_ = this->create_publisher<std_msgs::msg::Float32>(
      "debug_heading_err", 10);
    pursuit_debug_pub_ = this->create_publisher<std_msgs::msg::Float32>(
      "debug_pursuit_err", 10);

    waypoint_sub_ = this->create_subscription<geometry_msgs::msg::PoseArray>(
      waypoint_topic_, 10,
      std::bind(&StanleyControl::waypointCallback, this, _1));
    speed_sub_ = this->create_subscription<std_msgs::msg::Float32>(
      "pursuitspeedtarget", 10,
      std::bind(&StanleyControl::speedCallback, this, _1));
    metrics_sub_ = this->create_subscription<std_msgs::msg::Float32MultiArray>(
      "metrics_wayp", 10,
      std::bind(&StanleyControl::metricsCallback, this, _1));
    parameter_callback_handle_ = this->add_on_set_parameters_callback(
      std::bind(&StanleyControl::parametersCallback, this, std::placeholders::_1));

    timer_ = this->create_wall_timer(
      50ms, std::bind(&StanleyControl::timerCallback, this));
    reinit_timer_ = this->create_wall_timer(700ms, [this]() {
        std_msgs::msg::Bool message;
        message.data = true;
        reinit_pub_->publish(message);
        reinit_timer_->cancel();
      });

    RCLCPP_INFO(
      this->get_logger(),
      "Stanley: heading gain %.2f, cross-track gain %.2f, speed limit %.2f m/s",
      heading_gain_, cross_track_gain_, max_linear_velocity_);
  }

private:
  static double normalizeAngle(double angle)
  {
    return std::atan2(std::sin(angle), std::cos(angle));
  }

  rcl_interfaces::msg::SetParametersResult parametersCallback(
    const std::vector<rclcpp::Parameter> & parameters)
  {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    result.reason = "success";
    for (const auto & parameter : parameters)
    {
      const auto & name = parameter.get_name();
      if (name == "wheelbase") {
        wheelbase_ = parameter.as_double();
      } else if (name == "heading_err_gain") {
        heading_gain_ = parameter.as_double();
      } else if (name == "cross_track_err_gain") {
        cross_track_gain_ = parameter.as_double();
      } else if (name == "pursuit_gain") {
        pursuit_gain_ = parameter.as_double();
      } else if (name == "speed_softening") {
        speed_softening_ = parameter.as_double();
      } else if (name == "max_linear_velocity") {
        max_linear_velocity_ = parameter.as_double();
      } else if (name == "max_steering_angle") {
        max_steering_angle_ = parameter.as_double();
      } else if (name == "max_angular_velocity") {
        max_angular_velocity_ = parameter.as_double();
      }
    }
    if (wheelbase_ <= 0.0 || speed_softening_ <= 0.0 ||
      max_linear_velocity_ <= 0.0 || max_steering_angle_ <= 0.0 ||
      max_angular_velocity_ <= 0.0)
    {
      result.successful = false;
      result.reason = "controller dimensions and limits must be positive";
    }
    return result;
  }

  void speedCallback(const std_msgs::msg::Float32 & message)
  {
    command_.linear.x = std::clamp(
      static_cast<double>(message.data),
      -max_linear_velocity_, max_linear_velocity_);
  }

  void metricsCallback(const std_msgs::msg::Float32MultiArray & message)
  {
    if (message.data.size() <=
      static_cast<std::size_t>(common_wpt::CUR_LAT_DIST_SIGNED))
    {
      return;
    }
    signed_cross_track_error_ =
      message.data[common_wpt::CUR_LAT_DIST_SIGNED];
  }

  void waypointCallback(const geometry_msgs::msg::PoseArray & message)
  {
    if (message.poses.empty()) {
      return;
    }

    const auto & target = message.poses.front();
    tf2::Quaternion quaternion(
      target.orientation.x, target.orientation.y,
      target.orientation.z, target.orientation.w);
    double roll;
    double pitch;
    double target_yaw;
    tf2::Matrix3x3(quaternion).getRPY(roll, pitch, target_yaw);
    target_yaw = normalizeAngle(target_yaw);

    const double target_distance = std::hypot(
      target.position.x, target.position.y);
    const double alpha = std::atan2(target.position.y, target.position.x);
    const double pursuit_angle = target_distance > 1e-3 ?
      std::atan2(
        2.0 * wheelbase_ * std::sin(alpha), target_distance) : 0.0;
    const double heading_term = heading_gain_ * target_yaw;
    const double cross_track_term = std::atan2(
      cross_track_gain_ * signed_cross_track_error_,
      std::abs(command_.linear.x) + speed_softening_);
    const double pursuit_term = pursuit_gain_ * pursuit_angle;

    const double steering_angle = std::clamp(
      heading_term + cross_track_term + pursuit_term,
      -max_steering_angle_, max_steering_angle_);
    const double yaw_rate =
      command_.linear.x * std::tan(steering_angle) / wheelbase_;
    command_.angular.z = std::clamp(
      yaw_rate, -max_angular_velocity_, max_angular_velocity_);

    publishDebug(cross_track_term, heading_term, pursuit_term);
  }

  void publishDebug(
    double cross_track_term, double heading_term, double pursuit_term)
  {
    std_msgs::msg::Float32 message;
    message.data = static_cast<float>(cross_track_term);
    cross_track_debug_pub_->publish(message);
    message.data = static_cast<float>(heading_term);
    heading_debug_pub_->publish(message);
    message.data = static_cast<float>(pursuit_term);
    pursuit_debug_pub_->publish(message);
  }

  void timerCallback()
  {
    command_pub_->publish(command_);
  }

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr command_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr reinit_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr cross_track_debug_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr heading_debug_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pursuit_debug_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr waypoint_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr speed_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr metrics_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr reinit_timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
    parameter_callback_handle_;

  geometry_msgs::msg::Twist command_;
  std::string waypoint_topic_;
  std::string cmd_topic_;
  double wheelbase_{1.0};
  double heading_gain_{1.0};
  double cross_track_gain_{1.0};
  double pursuit_gain_{0.0};
  double speed_softening_{0.5};
  double max_linear_velocity_{1.0};
  double max_steering_angle_{0.5};
  double max_angular_velocity_{1.0};
  double signed_cross_track_error_{0.0};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<StanleyControl>());
  rclcpp::shutdown();
  return 0;
}
