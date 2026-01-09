#include <memory>
#include <string>
#include <chrono>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

class DetectedDockPosePublisher : public rclcpp::Node
{
public:
  DetectedDockPosePublisher()
  : Node("detected_dock_pose_publisher")
  {
    declare_parameter("parent_frame", "camera_color_frame");
    declare_parameter("child_frame", "tag36h11:0");
    declare_parameter("publish_rate", 10.0);

    // Freshness / latching behavior
    declare_parameter("max_tf_age", 0.25);          // seconds: reject stale TF
    declare_parameter("hold_last_pose", 10.0);      // seconds: keep publishing after loss (final approach)
    declare_parameter("latch_max_range", 0.8);      // meters: only latch if tag seen closer than this
    declare_parameter("output_frame", "map");       // publish in same frame as dock pose if possible

    parent_frame_ = get_parameter("parent_frame").as_string();
    child_frame_  = get_parameter("child_frame").as_string();
    publish_rate_ = get_parameter("publish_rate").as_double();

    max_tf_age_s_      = get_parameter("max_tf_age").as_double();
    hold_last_pose_s_  = get_parameter("hold_last_pose").as_double();
    latch_max_range_m_ = get_parameter("latch_max_range").as_double();
    output_frame_      = get_parameter("output_frame").as_string();

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    dock_pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("detected_dock_pose", 10);

    auto period_ms = std::chrono::milliseconds(static_cast<int>(1000.0 / publish_rate_));
    timer_ = create_wall_timer(period_ms, std::bind(&DetectedDockPosePublisher::timer_callback, this));

    RCLCPP_INFO(get_logger(),
      "Dock pose publisher: %s -> %s, output_frame=%s",
      parent_frame_.c_str(), child_frame_.c_str(), output_frame_.c_str());
  }

private:
  void timer_callback()
  {
    const auto now = get_clock()->now();

    // 1) Try lookup latest camera->tag TF
    geometry_msgs::msg::TransformStamped cam_T_tag;
    try {
      cam_T_tag = tf_buffer_->lookupTransform(parent_frame_, child_frame_, tf2::TimePointZero);
    } catch (...) {
      publish_latched_if_valid(now);
      return;
    }

    // 2) Reject stale TF (prevents “ghost pose into wall behind wall”)
    const rclcpp::Time tf_stamp(cam_T_tag.header.stamp);
    if ((now - tf_stamp).seconds() > max_tf_age_s_) {
      publish_latched_if_valid(now);
      return;
    }

    // 3) Build tag pose in camera frame
    geometry_msgs::msg::PoseStamped tag_pose_cam;
    tag_pose_cam.header.stamp = tf_stamp;
    tag_pose_cam.header.frame_id = parent_frame_;
    tag_pose_cam.pose.position.x = cam_T_tag.transform.translation.x;
    tag_pose_cam.pose.position.y = cam_T_tag.transform.translation.y;
    tag_pose_cam.pose.position.z = cam_T_tag.transform.translation.z;
    tag_pose_cam.pose.orientation = cam_T_tag.transform.rotation;

    // Only allow latching if we were “close enough”
    if (tag_pose_cam.pose.position.z > latch_max_range_m_) {
      // Far away: don’t latch. Publish only when visible.
      geometry_msgs::msg::PoseStamped out = tag_pose_cam;
      out.header.stamp = now;  // make it fresh-ish
      dock_pose_pub_->publish(out);
      have_last_pose_ = false;
      return;
    }

    // 4) Transform to output frame (map/odom) to reduce TF timing issues in dock plugin
    geometry_msgs::msg::PoseStamped tag_pose_out;
    try {
      tag_pose_out = tf_buffer_->transform(tag_pose_cam, output_frame_, tf2::durationFromSec(0.05));
    } catch (...) {
      publish_latched_if_valid(now);
      return;
    }

    // 5) Latch + publish as “fresh”
    last_pose_out_ = tag_pose_out;
    last_detection_time_ = now;
    have_last_pose_ = true;

    last_pose_out_.header.stamp = now;
    dock_pose_pub_->publish(last_pose_out_);
  }

  void publish_latched_if_valid(const rclcpp::Time & now)
  {
    if (!have_last_pose_) return;

    if ((now - last_detection_time_).seconds() > hold_last_pose_s_) {
      have_last_pose_ = false;
      return;
    }

    auto msg = last_pose_out_;
    msg.header.stamp = now;   // critical: prevents “timeout exceeded” in dock plugin
    dock_pose_pub_->publish(msg);
  }

  // Params
  std::string parent_frame_, child_frame_, output_frame_;
  double publish_rate_{10.0};
  double max_tf_age_s_{0.25};
  double hold_last_pose_s_{10.0};
  double latch_max_range_m_{0.8};

  // ROS infra
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr dock_pose_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  // Latch state (MUST be members)
  geometry_msgs::msg::PoseStamped last_pose_out_;
  rclcpp::Time last_detection_time_{0, 0, RCL_ROS_TIME};
  bool have_last_pose_{false};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DetectedDockPosePublisher>());
  rclcpp::shutdown();
  return 0;
}
