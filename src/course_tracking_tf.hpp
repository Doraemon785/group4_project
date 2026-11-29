#pragma once

#include <algorithm>
#include <cmath>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_core/exceptions.hpp"
#include "rclcpp/time.hpp"
#include "tf2_ros/buffer.h"

namespace tony_slam
{
inline void requireTrackingTransform(
  const tf2_ros::Buffer & buffer, const geometry_msgs::msg::PoseStamped & pose,
  const std::string & path_frame, const rclcpp::Time & now, double tolerance, double stamp_lead)
{
  const rclcpp::Time pose_stamp(pose.header.stamp, now.get_clock_type());
  const double pose_age = (now - pose_stamp).seconds();
  if (pose_stamp.nanoseconds() == 0 || std::abs(pose_age) > tolerance) {
    throw nav2_core::PlannerException("Course TF: " + pose.header.frame_id +
      " pose: now-stamp=" + std::to_string(pose_age) + " s, tolerance=" +
      std::to_string(tolerance) + " s, stamp_ns=" + std::to_string(pose_stamp.nanoseconds()));
  }
  if (path_frame == pose.header.frame_id) {return;}
  try {
    // Check the actual controller buffer, not a second listener which may be fresher.
    const auto latest = buffer.lookupTransform(pose.header.frame_id, path_frame, tf2::TimePointZero);
    const rclcpp::Time stamp(latest.header.stamp, now.get_clock_type());
    const double age = (now - stamp).seconds() + stamp_lead;
    if (stamp.nanoseconds() == 0 || std::abs(age) > tolerance) {
      throw nav2_core::PlannerException(
              "Course TF: map-to-odom scan age " + std::to_string(age) + " s, now-stamp=" +
              std::to_string((now - stamp).seconds()) + " s, lead=" +
              std::to_string(stamp_lead) + " s, tolerance=" + std::to_string(tolerance) + " s");
    }
    // RPP tracks in the same time slice as its measured odom pose.
    buffer.lookupTransform(path_frame, pose.header.frame_id, pose_stamp);
  } catch (const tf2::TransformException & error) {
    throw nav2_core::PlannerException(std::string("Course TF: ") + error.what() +
      "; pose now-stamp=" + std::to_string(pose_age) + " s");
  }
}
// The costmap pose can lag a listener update. Re-read both edges from the
// controller's buffer and reconstruct the base pose at one real sample time.
inline geometry_msgs::msg::PoseStamped latestTrackingPose(
  const tf2_ros::Buffer & buffer, const std::string & local_frame, const std::string & base_frame,
  const std::string & path_frame, const rclcpp::Time & now, double tolerance, double stamp_lead)
{
  try {
    const auto odom = buffer.lookupTransform(local_frame, base_frame, tf2::TimePointZero);
    auto common = rclcpp::Time(odom.header.stamp, now.get_clock_type());
    if (path_frame != local_frame) {
      const auto world = buffer.lookupTransform(local_frame, path_frame, tf2::TimePointZero);
      common = std::min(common, rclcpp::Time(world.header.stamp, now.get_clock_type()));
    }
    if (common.nanoseconds() == 0) {
      throw nav2_core::PlannerException("Course TF: no stamped base pose");
    }
    const auto measured = buffer.lookupTransform(local_frame, base_frame, common);
    geometry_msgs::msg::PoseStamped pose;
    pose.header = measured.header;
    pose.pose.position.x = measured.transform.translation.x;
    pose.pose.position.y = measured.transform.translation.y;
    pose.pose.position.z = measured.transform.translation.z;
    pose.pose.orientation = measured.transform.rotation;
    requireTrackingTransform(buffer, pose, path_frame, now, tolerance, stamp_lead);
    return pose;
  } catch (const tf2::TransformException & error) {
    throw nav2_core::PlannerException(std::string("Course TF: ") + error.what());
  }
}

}  // namespace tony_slam
