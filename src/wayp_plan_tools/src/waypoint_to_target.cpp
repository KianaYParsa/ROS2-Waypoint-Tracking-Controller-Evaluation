#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_array.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

#include "wayp_plan_tools/common.hpp"

using namespace std::chrono_literals;
using std::placeholders::_1;

class WaypointToTarget : public rclcpp::Node
{
public:
  WaypointToTarget() : Node("waypoint_to_target_node")
  {
    metrics_.data.assign(common_wpt::NOT_USED_YET, 0.0F);
    configureMarkers();

    waypoint_topic_ = this->declare_parameter<std::string>(
      "waypoint_topic", "waypointarray");
    lookahead_min_ = this->declare_parameter<double>("lookahead_min", 1.5);
    lookahead_max_ = this->declare_parameter<double>("lookahead_max", 2.5);
    mps_alpha_ = this->declare_parameter<double>("mps_alpha", 0.3);
    mps_beta_ = this->declare_parameter<double>("mps_beta", 1.0);
    static_speed_ = this->declare_parameter<double>("static_speed", 1.0);
    static_speed_enabled_ = this->declare_parameter<bool>(
      "static_speed_enabled", false);
    max_speed_ = this->declare_parameter<double>("max_speed", 1.0);
    local_frame_ = this->declare_parameter<std::string>(
      "tf_frame_id", "base_link");
    global_frame_ = this->declare_parameter<std::string>(
      "tf_child_frame_id", "map");
    interpolate_waypoints_ = this->declare_parameter<bool>(
      "interpolate_waypoints", true);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
      "pursuitviz", 10);
    speed_pub_ = this->create_publisher<std_msgs::msg::Float32>(
      "pursuitspeedtarget", 10);
    target_pub_ = this->create_publisher<geometry_msgs::msg::PoseArray>(
      "targetpoints", 10);
    metrics_pub_ = this->create_publisher<std_msgs::msg::Float32MultiArray>(
      "metrics_wayp", 10);

    waypoint_sub_ = this->create_subscription<geometry_msgs::msg::PoseArray>(
      waypoint_topic_, 10, std::bind(&WaypointToTarget::waypointCallback, this, _1));
    speed_sub_ = this->create_subscription<std_msgs::msg::Float32MultiArray>(
      "waypointarray_speeds", 10,
      std::bind(&WaypointToTarget::speedCallback, this, _1));
    reinit_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      "control_reinit", 10,
      std::bind(&WaypointToTarget::reinitCallback, this, _1));

    parameter_callback_handle_ = this->add_on_set_parameters_callback(
      std::bind(&WaypointToTarget::parametersCallback, this, std::placeholders::_1));
    timer_ = this->create_wall_timer(
      50ms, std::bind(&WaypointToTarget::timerCallback, this));

    RCLCPP_INFO(
      this->get_logger(),
      "waypoint_to_target started: lookahead %.2f..%.2f m, speed limit %.2f m/s",
      lookahead_min_, lookahead_max_, max_speed_);
  }

private:
  struct Projection
  {
    bool valid{false};
    int segment{0};
    double ratio{0.0};
    double distance{std::numeric_limits<double>::max()};
    double signed_distance{0.0};
    geometry_msgs::msg::Point point;
  };

  rcl_interfaces::msg::SetParametersResult parametersCallback(
    const std::vector<rclcpp::Parameter> & parameters)
  {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    result.reason = "success";

    for (const auto & parameter : parameters)
    {
      const auto & name = parameter.get_name();
      if (name == "lookahead_min") {
        lookahead_min_ = parameter.as_double();
      } else if (name == "lookahead_max") {
        lookahead_max_ = parameter.as_double();
      } else if (name == "mps_alpha") {
        mps_alpha_ = parameter.as_double();
      } else if (name == "mps_beta") {
        mps_beta_ = parameter.as_double();
      } else if (name == "static_speed") {
        static_speed_ = parameter.as_double();
      } else if (name == "static_speed_enabled") {
        static_speed_enabled_ = parameter.as_bool();
      } else if (name == "max_speed") {
        max_speed_ = parameter.as_double();
      } else if (name == "interpolate_waypoints") {
        interpolate_waypoints_ = parameter.as_bool();
      }
    }

    if (lookahead_min_ <= 0.0 || lookahead_max_ < lookahead_min_) {
      result.successful = false;
      result.reason = "lookahead must satisfy 0 < min <= max";
    }
    return result;
  }

  static double pointDistance(
    const geometry_msgs::msg::Point & first,
    const geometry_msgs::msg::Point & second)
  {
    return std::hypot(second.x - first.x, second.y - first.y);
  }

  static geometry_msgs::msg::Quaternion yawToQuaternion(double yaw)
  {
    tf2::Quaternion quaternion;
    quaternion.setRPY(0.0, 0.0, yaw);
    return tf2::toMsg(quaternion);
  }

  int segmentCount() const
  {
    if (waypoints_.poses.size() < 2) {
      return 0;
    }
    return closed_loop_ ?
      static_cast<int>(waypoints_.poses.size()) :
      static_cast<int>(waypoints_.poses.size()) - 1;
  }

  int nextWaypoint(int segment) const
  {
    return (segment + 1) % static_cast<int>(waypoints_.poses.size());
  }

  Projection projectToSegment(int segment) const
  {
    Projection projection;
    const int next = nextWaypoint(segment);
    const auto & start = waypoints_.poses[segment].position;
    const auto & end = waypoints_.poses[next].position;
    const double dx = end.x - start.x;
    const double dy = end.y - start.y;
    const double length_squared = dx * dx + dy * dy;
    if (length_squared < 1e-9) {
      return projection;
    }

    const double px = current_pose_.position.x - start.x;
    const double py = current_pose_.position.y - start.y;
    projection.ratio = std::clamp(
      (px * dx + py * dy) / length_squared, 0.0, 1.0);
    projection.point.x = start.x + projection.ratio * dx;
    projection.point.y = start.y + projection.ratio * dy;
    projection.point.z = start.z + projection.ratio * (end.z - start.z);

    const double error_x = current_pose_.position.x - projection.point.x;
    const double error_y = current_pose_.position.y - projection.point.y;
    projection.distance = std::hypot(error_x, error_y);

    // Positive means the path is to the vehicle's left.
    const double path_cross_vehicle = dx * error_y - dy * error_x;
    projection.signed_distance =
      path_cross_vehicle > 0.0 ? -projection.distance : projection.distance;
    if (std::abs(path_cross_vehicle) < 1e-9) {
      projection.signed_distance = 0.0;
    }
    projection.segment = segment;
    projection.valid = true;
    return projection;
  }

  Projection findClosestProjection()
  {
    Projection best;
    const int count = segmentCount();
    if (count == 0) {
      return best;
    }

    auto consider = [this, &best](int segment) {
        const Projection candidate = projectToSegment(segment);
        const bool clearly_closer =
          candidate.distance < best.distance - 1e-4;
        const bool same_distance_but_forward =
          std::abs(candidate.distance - best.distance) <= 1e-4 &&
          candidate.ratio < best.ratio;
        if (candidate.valid && (clearly_closer || same_distance_but_forward)) {
          best = candidate;
        }
      };

    if (full_search_ || closest_segment_ < 0 || closest_segment_ >= count)
    {
      for (int segment = 0; segment < count; ++segment) {
        consider(segment);
      }
    }
    else if (closed_loop_)
    {
      for (int offset = -10; offset <= 30; ++offset) {
        const int segment = (closest_segment_ + offset + count) % count;
        consider(segment);
      }
    }
    else
    {
      const int first = std::max(0, closest_segment_ - 10);
      const int last = std::min(count - 1, closest_segment_ + 30);
      for (int segment = first; segment <= last; ++segment) {
        consider(segment);
      }
    }

    full_search_ = false;
    if (best.valid) {
      closest_segment_ = best.segment;
    }
    return best;
  }

  double calculateLookahead(double speed) const
  {
    speed = std::abs(speed);
    if (speed <= mps_alpha_) {
      return lookahead_min_;
    }
    if (speed >= mps_beta_ || mps_beta_ <= mps_alpha_) {
      return lookahead_max_;
    }
    const double ratio = (speed - mps_alpha_) / (mps_beta_ - mps_alpha_);
    return lookahead_min_ + ratio * (lookahead_max_ - lookahead_min_);
  }

  double selectedSpeed(int waypoint_index) const
  {
    double speed = static_speed_enabled_ ? static_speed_ : 0.0;
    if (!static_speed_enabled_ &&
      waypoint_index >= 0 &&
      waypoint_index < static_cast<int>(waypoint_speeds_.size()))
    {
      speed = waypoint_speeds_[waypoint_index];
    }
    if (max_speed_ > 0.0) {
      speed = std::clamp(speed, -max_speed_, max_speed_);
    }
    return speed;
  }

  geometry_msgs::msg::Pose targetAlongPath(
    const Projection & projection,
    double lookahead,
    int & target_waypoint,
    bool & reached_end) const
  {
    geometry_msgs::msg::Pose target;
    int segment = projection.segment;
    geometry_msgs::msg::Point start = projection.point;
    double remaining = lookahead;
    const int count = segmentCount();
    reached_end = false;

    for (int step = 0; step <= count; ++step)
    {
      const int next = nextWaypoint(segment);
      const auto & end = waypoints_.poses[next].position;
      const auto & segment_start = waypoints_.poses[segment].position;
      const double segment_yaw = std::atan2(
        end.y - segment_start.y, end.x - segment_start.x);
      const double available = pointDistance(start, end);

      if (remaining <= available && available > 1e-9)
      {
        const double ratio = interpolate_waypoints_ ? remaining / available : 1.0;
        target.position.x = start.x + ratio * (end.x - start.x);
        target.position.y = start.y + ratio * (end.y - start.y);
        target.position.z = start.z + ratio * (end.z - start.z);
        target.orientation = yawToQuaternion(segment_yaw);
        target_waypoint = next;
        return target;
      }

      remaining -= available;
      target.position = end;
      target.orientation = yawToQuaternion(segment_yaw);
      target_waypoint = next;

      if (!closed_loop_ && next == static_cast<int>(waypoints_.poses.size()) - 1)
      {
        reached_end = true;
        return target;
      }

      segment = next;
      start = end;
    }

    return target;
  }

  bool updateTransform()
  {
    try
    {
      const auto vehicle_in_map = tf_buffer_->lookupTransform(
        global_frame_, local_frame_, tf2::TimePointZero);
      map_to_vehicle_ = tf_buffer_->lookupTransform(
        local_frame_, global_frame_, tf2::TimePointZero);

      current_pose_.position.x = vehicle_in_map.transform.translation.x;
      current_pose_.position.y = vehicle_in_map.transform.translation.y;
      current_pose_.position.z = vehicle_in_map.transform.translation.z;
      current_pose_.orientation = vehicle_in_map.transform.rotation;
      transform_ready_ = true;
    }
    catch (const tf2::TransformException &)
    {
      return false;
    }
    return true;
  }

  void updateTarget()
  {
    const Projection projection = findClosestProjection();
    if (!projection.valid) {
      return;
    }

    const double speed = selectedSpeed(projection.segment);
    speed_message_.data = static_cast<float>(speed);
    const double lookahead = calculateLookahead(speed);

    int target_waypoint = projection.segment;
    bool reached_end = false;
    const auto target_global = targetAlongPath(
      projection, lookahead, target_waypoint, reached_end);

    geometry_msgs::msg::Pose closest_global;
    closest_global.position = projection.point;
    const int next = nextWaypoint(projection.segment);
    closest_global.orientation = yawToQuaternion(std::atan2(
      waypoints_.poses[next].position.y -
      waypoints_.poses[projection.segment].position.y,
      waypoints_.poses[next].position.x -
      waypoints_.poses[projection.segment].position.x));

    geometry_msgs::msg::Pose target_local;
    geometry_msgs::msg::Pose closest_local;
    tf2::doTransform(target_global, target_local, map_to_vehicle_);
    tf2::doTransform(closest_global, closest_local, map_to_vehicle_);

    target_array_.header.stamp = this->now();
    target_array_.header.frame_id = local_frame_;
    target_array_.poses.assign(1, target_local);

    const double lateral_error = projection.distance;
    if (sample_count_ == 0) {
      average_distance_ = lateral_error;
    } else {
      average_distance_ =
        (average_distance_ * sample_count_ + lateral_error) /
        static_cast<double>(sample_count_ + 1);
    }
    ++sample_count_;
    maximum_distance_ = std::max(maximum_distance_, lateral_error);

    metrics_.data[common_wpt::CUR_LAT_DIST_SIGNED] =
      static_cast<float>(projection.signed_distance);
    metrics_.data[common_wpt::CUR_LAT_DIST_ABS] =
      static_cast<float>(lateral_error);
    metrics_.data[common_wpt::AVG_LAT_DISTANCE] =
      static_cast<float>(average_distance_);
    metrics_.data[common_wpt::MAX_LAT_DISTANCE] =
      static_cast<float>(maximum_distance_);
    metrics_.data[common_wpt::CUR_WAYPOINT_ID] =
      static_cast<float>(projection.segment);
    metrics_.data[common_wpt::TRG_WAYPOINT_ID] =
      static_cast<float>(target_waypoint);
    metrics_.data[common_wpt::TRG_WAY_LON_DIST] =
      static_cast<float>(std::hypot(
        target_local.position.x, target_local.position.y));
    metrics_.data[common_wpt::ACT_LOOK_DIST] = static_cast<float>(lookahead);
    metrics_.data[common_wpt::CUR_CROSS_TRACK] =
      static_cast<float>(projection.signed_distance);

    if (reached_end && !closed_loop_) {
      speed_message_.data = 0.0F;
    }

    updateMarkers(target_local, closest_local, projection.signed_distance);
    target_ready_ = true;
  }

  void configureMarkers()
  {
    target_marker_.ns = "pursuit_goal";
    target_marker_.id = 0;
    target_marker_.type = visualization_msgs::msg::Marker::CYLINDER;
    target_marker_.action = visualization_msgs::msg::Marker::MODIFY;
    target_marker_.scale.x = 0.6;
    target_marker_.scale.y = 0.6;
    target_marker_.scale.z = 0.8;
    target_marker_.color.r = 1.0F;
    target_marker_.color.g = 0.76F;
    target_marker_.color.b = 0.03F;
    target_marker_.color.a = 1.0F;

    closest_marker_.ns = "pursuit_closest";
    closest_marker_.id = 1;
    closest_marker_.type = visualization_msgs::msg::Marker::CYLINDER;
    closest_marker_.action = visualization_msgs::msg::Marker::MODIFY;
    closest_marker_.scale.x = 0.4;
    closest_marker_.scale.y = 0.4;
    closest_marker_.scale.z = 0.8;
    closest_marker_.color.r = 0.91F;
    closest_marker_.color.g = 0.12F;
    closest_marker_.color.b = 0.39F;
    closest_marker_.color.a = 1.0F;

    cross_track_marker_.ns = "cross_track_marker";
    cross_track_marker_.id = 2;
    cross_track_marker_.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    cross_track_marker_.action = visualization_msgs::msg::Marker::MODIFY;
    cross_track_marker_.scale.z = 0.6;
    cross_track_marker_.color.r = 1.0F;
    cross_track_marker_.color.g = 0.76F;
    cross_track_marker_.color.b = 0.03F;
    cross_track_marker_.color.a = 1.0F;

    marker_array_.markers.resize(3);
  }

  void updateMarkers(
    const geometry_msgs::msg::Pose & target,
    const geometry_msgs::msg::Pose & closest,
    double signed_distance)
  {
    const auto stamp = this->now();
    target_marker_.header.frame_id = local_frame_;
    target_marker_.header.stamp = stamp;
    target_marker_.pose = target;
    closest_marker_.header.frame_id = local_frame_;
    closest_marker_.header.stamp = stamp;
    closest_marker_.pose = closest;
    cross_track_marker_.header.frame_id = local_frame_;
    cross_track_marker_.header.stamp = stamp;
    cross_track_marker_.pose = closest;
    cross_track_marker_.pose.position.z += 1.2;
    cross_track_marker_.text =
      std::to_string(std::round(signed_distance * 100.0) / 100.0) + " m";

    marker_array_.markers[0] = target_marker_;
    marker_array_.markers[1] = closest_marker_;
    marker_array_.markers[2] = cross_track_marker_;
  }

  void waypointCallback(const geometry_msgs::msg::PoseArray & message)
  {
    if (message.poses.size() < 2) {
      RCLCPP_WARN(this->get_logger(), "Ignoring waypoint path with fewer than 2 poses");
      return;
    }

    const bool size_changed = waypoints_.poses.size() != message.poses.size();
    waypoints_ = message;
    const double closure = pointDistance(
      waypoints_.poses.front().position, waypoints_.poses.back().position);
    closed_loop_ = closure < 4.0;
    if (size_changed) {
      full_search_ = true;
    }
  }

  void speedCallback(const std_msgs::msg::Float32MultiArray & message)
  {
    waypoint_speeds_ = message.data;
  }

  void reinitCallback(const std_msgs::msg::Bool & message)
  {
    if (!message.data) {
      return;
    }
    full_search_ = true;
    target_ready_ = false;
    sample_count_ = 0;
    average_distance_ = 0.0;
    maximum_distance_ = 0.0;
  }

  void timerCallback()
  {
    if (!updateTransform() || waypoints_.poses.size() < 2) {
      return;
    }

    updateTarget();
    if (!target_ready_) {
      return;
    }

    marker_pub_->publish(marker_array_);
    target_pub_->publish(target_array_);
    speed_pub_->publish(speed_message_);
    metrics_pub_->publish(metrics_);
  }

  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr speed_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr target_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr metrics_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr waypoint_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr speed_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr reinit_sub_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
    parameter_callback_handle_;

  geometry_msgs::msg::PoseArray waypoints_;
  std::vector<float> waypoint_speeds_;
  geometry_msgs::msg::Pose current_pose_;
  geometry_msgs::msg::TransformStamped map_to_vehicle_;
  geometry_msgs::msg::PoseArray target_array_;
  std_msgs::msg::Float32 speed_message_;
  std_msgs::msg::Float32MultiArray metrics_;
  visualization_msgs::msg::Marker target_marker_;
  visualization_msgs::msg::Marker closest_marker_;
  visualization_msgs::msg::Marker cross_track_marker_;
  visualization_msgs::msg::MarkerArray marker_array_;

  std::string waypoint_topic_;
  std::string local_frame_;
  std::string global_frame_;
  double lookahead_min_{1.5};
  double lookahead_max_{2.5};
  double mps_alpha_{0.3};
  double mps_beta_{1.0};
  double static_speed_{1.0};
  double max_speed_{1.0};
  double average_distance_{0.0};
  double maximum_distance_{0.0};
  int sample_count_{0};
  int closest_segment_{0};
  bool static_speed_enabled_{false};
  bool interpolate_waypoints_{true};
  bool closed_loop_{false};
  bool full_search_{true};
  bool transform_ready_{false};
  bool target_ready_{false};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<WaypointToTarget>());
  rclcpp::shutdown();
  return 0;
}
