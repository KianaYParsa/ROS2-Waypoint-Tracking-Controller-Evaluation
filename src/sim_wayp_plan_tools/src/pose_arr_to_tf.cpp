#include <cmath>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/transform_broadcaster.h"

using std::placeholders::_1;

class PoseArrayToTf : public rclcpp::Node
{
public:
    PoseArrayToTf() : Node("vehicle_pose_to_tf_node")
    {
        odometry_topic_ = this->declare_parameter<std::string>(
            "odometry_topic", "/model/vehicle_blue/odometry");
        parent_frame_ = this->declare_parameter<std::string>("parent_frame", "map");
        child_frame_ = this->declare_parameter<std::string>("child_frame", "base_link");
        initial_x_ = this->declare_parameter<double>("initial_x", 0.0);
        initial_y_ = this->declare_parameter<double>("initial_y", 0.0);
        initial_z_ = this->declare_parameter<double>("initial_z", 0.0);
        initial_yaw_ = this->declare_parameter<double>("initial_yaw", 0.0);

        sub_odometry_ = this->create_subscription<nav_msgs::msg::Odometry>(
            odometry_topic_, 10,
            std::bind(&PoseArrayToTf::odometryCallback, this, _1));
        tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

        RCLCPP_INFO(
            this->get_logger(), "Publishing %s -> %s TF from %s",
            parent_frame_.c_str(), child_frame_.c_str(), odometry_topic_.c_str());
    }

private:
    void odometryCallback(const nav_msgs::msg::Odometry &odometry)
    {
        geometry_msgs::msg::TransformStamped transform;
        transform.header.stamp = odometry.header.stamp;
        if (transform.header.stamp.sec == 0 && transform.header.stamp.nanosec == 0)
        {
            transform.header.stamp = this->now();
        }
        transform.header.frame_id = parent_frame_;
        transform.child_frame_id = child_frame_;
        const double cos_yaw = std::cos(initial_yaw_);
        const double sin_yaw = std::sin(initial_yaw_);
        transform.transform.translation.x = initial_x_ +
            cos_yaw * odometry.pose.pose.position.x -
            sin_yaw * odometry.pose.pose.position.y;
        transform.transform.translation.y = initial_y_ +
            sin_yaw * odometry.pose.pose.position.x +
            cos_yaw * odometry.pose.pose.position.y;
        transform.transform.translation.z =
            initial_z_ + odometry.pose.pose.position.z;

        tf2::Quaternion initial_rotation;
        initial_rotation.setRPY(0.0, 0.0, initial_yaw_);
        tf2::Quaternion odometry_rotation;
        tf2::fromMsg(odometry.pose.pose.orientation, odometry_rotation);
        transform.transform.rotation = tf2::toMsg(
            initial_rotation * odometry_rotation);
        tf_broadcaster_->sendTransform(transform);
    }

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odometry_;
    std::string odometry_topic_;
    std::string parent_frame_;
    std::string child_frame_;
    double initial_x_{0.0};
    double initial_y_{0.0};
    double initial_z_{0.0};
    double initial_yaw_{0.0};
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PoseArrayToTf>());
    rclcpp::shutdown();
    return 0;
}
