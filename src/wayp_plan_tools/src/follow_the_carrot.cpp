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

using namespace std::chrono_literals;
using std::placeholders::_1;

class FollowTheCarrot : public rclcpp::Node
{
public:
  FollowTheCarrot() : Node("follow_the_carrot_node")
  {
    waypoint_topic_ = this->declare_parameter<std::string>(
      "waypoint_topic", "targetpoints");
    cmd_topic_ = this->declare_parameter<std::string>(
      "cmd_topic", "/model/vehicle_blue/cmd_vel");
    wheelbase_ = this->declare_parameter<double>("wheelbase", 1.0);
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
    waypoint_sub_ = this->create_subscription<geometry_msgs::msg::PoseArray>(
      waypoint_topic_, 10,
      std::bind(&FollowTheCarrot::waypointCallback, this, _1));
    speed_sub_ = this->create_subscription<std_msgs::msg::Float32>(
      "pursuitspeedtarget", 10,
      std::bind(&FollowTheCarrot::speedCallback, this, _1));
    parameter_callback_handle_ = this->add_on_set_parameters_callback(
      std::bind(
        &FollowTheCarrot::parametersCallback, this, std::placeholders::_1));
    timer_ = this->create_wall_timer(
      50ms, std::bind(&FollowTheCarrot::timerCallback, this));

    // Delay the reset until the waypoint pipeline has subscribed, without
    // blocking the executor during node construction.
    reinit_timer_ = this->create_wall_timer(700ms, [this]() {
        std_msgs::msg::Bool message;
        message.data = true;
        reinit_pub_->publish(message);
        reinit_timer_->cancel();
      });

    RCLCPP_INFO(
      this->get_logger(),
      "Follow-the-Carrot: wheelbase %.2f m, speed limit %.2f m/s, steering limit %.2f rad",
      wheelbase_, max_linear_velocity_, max_steering_angle_);
  }

private:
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
      } else if (name == "max_linear_velocity") {
        max_linear_velocity_ = parameter.as_double();
      } else if (name == "max_steering_angle") {
        max_steering_angle_ = parameter.as_double();
      } else if (name == "max_angular_velocity") {
        max_angular_velocity_ = parameter.as_double();
      }
    }
    if (wheelbase_ <= 0.0 || max_linear_velocity_ <= 0.0 ||
      max_steering_angle_ <= 0.0 || max_angular_velocity_ <= 0.0)
    {
      result.successful = false;
      result.reason = "controller limits and wheelbase must be positive";
    }
    return result;
  }

  void speedCallback(const std_msgs::msg::Float32 & message)
  {
    command_.linear.x = std::clamp(
      static_cast<double>(message.data),
      -max_linear_velocity_, max_linear_velocity_);
  }

  void waypointCallback(const geometry_msgs::msg::PoseArray & message)
  {
    if (message.poses.empty()) {
      return;
    }

    const auto & target = message.poses.front().position;
    const double target_distance = std::hypot(target.x, target.y);
    if (target_distance < 1e-3) {
      command_.angular.z = 0.0;
      return;
    }

    // Follow-the-Carrot points the front wheels directly at the target. The
    // Gazebo Ackermann plugin expects yaw rate, not the steering-joint angle.
    const double steering_angle = std::clamp(
      std::atan2(target.y, target.x),
      -max_steering_angle_, max_steering_angle_);
    const double yaw_rate =
      command_.linear.x * std::tan(steering_angle) / wheelbase_;
    command_.angular.z = std::clamp(
      yaw_rate, -max_angular_velocity_, max_angular_velocity_);
  }

  void timerCallback()
  {
    command_pub_->publish(command_);
  }

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr command_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr reinit_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr waypoint_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr speed_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr reinit_timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
    parameter_callback_handle_;

  geometry_msgs::msg::Twist command_;
  std::string waypoint_topic_;
  std::string cmd_topic_;
  double wheelbase_{1.0};
  double max_linear_velocity_{1.0};
  double max_steering_angle_{0.5};
  double max_angular_velocity_{1.0};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FollowTheCarrot>());
  rclcpp::shutdown();
  return 0;
}
