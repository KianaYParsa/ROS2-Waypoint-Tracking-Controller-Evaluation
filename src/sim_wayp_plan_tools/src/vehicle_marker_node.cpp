#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker.hpp"

using namespace std::chrono_literals;

class VehicleMarkerNode : public rclcpp::Node
{
public:
  VehicleMarkerNode() : Node("vehicle_marker_node")
  {
    fixed_frame_ = this->declare_parameter<std::string>("fixed_frame", "map");
    vehicle_frame_ = this->declare_parameter<std::string>(
      "vehicle_frame", "base_link");
    marker_topic_ = this->declare_parameter<std::string>(
      "marker_topic", "vehicle_marker");

    marker_.ns = "vehicle";
    marker_.id = 0;
    marker_.type = visualization_msgs::msg::Marker::CUBE;
    marker_.action = visualization_msgs::msg::Marker::ADD;
    marker_.scale.x = 3.0;
    marker_.scale.y = 1.5;
    marker_.scale.z = 0.30;
    marker_.color.r = 0.05F;
    marker_.color.g = 0.45F;
    marker_.color.b = 1.0F;
    marker_.color.a = 0.95F;
    marker_.lifetime = rclcpp::Duration::from_seconds(0.25);

    marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>(
      marker_topic_, 10);
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    timer_ = this->create_wall_timer(
      100ms, std::bind(&VehicleMarkerNode::publishMarker, this));

    RCLCPP_INFO(
      this->get_logger(),
      "Publishing vehicle marker on %s from TF %s -> %s at 10 Hz",
      marker_pub_->get_topic_name(), fixed_frame_.c_str(), vehicle_frame_.c_str());
  }

private:
  void publishMarker()
  {
    geometry_msgs::msg::TransformStamped transform;
    try
    {
      transform = tf_buffer_->lookupTransform(
        fixed_frame_, vehicle_frame_, tf2::TimePointZero);
    }
    catch (const tf2::TransformException & exception)
    {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "Waiting for TF %s -> %s: %s",
        fixed_frame_.c_str(), vehicle_frame_.c_str(), exception.what());
      return;
    }

    marker_.header.stamp = this->now();
    marker_.header.frame_id = fixed_frame_;
    marker_.pose.position.x = transform.transform.translation.x;
    marker_.pose.position.y = transform.transform.translation.y;
    marker_.pose.position.z = transform.transform.translation.z;
    marker_.pose.orientation = transform.transform.rotation;
    marker_pub_->publish(marker_);
  }

  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  visualization_msgs::msg::Marker marker_;
  std::string fixed_frame_;
  std::string vehicle_frame_;
  std::string marker_topic_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<VehicleMarkerNode>());
  rclcpp::shutdown();
  return 0;
}
