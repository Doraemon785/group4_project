#include <iostream>
#include <stdexcept>

#include "../src/course_tracking_tf.hpp"

int main()
{
  const auto clock = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
  tf2_ros::Buffer buffer(clock);
  buffer.setUsingDedicatedThread(true);
  const rclcpp::Time now(165, 200000000, RCL_ROS_TIME);
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "odom";
  pose.header.stamp = rclcpp::Time(165, 100000000, RCL_ROS_TIME);
  auto map_transform = [&](int sec, unsigned ns) {
    geometry_msgs::msg::TransformStamped tf;
    tf.header.frame_id = "map";
    tf.child_frame_id = "odom";
    tf.header.stamp = rclcpp::Time(sec, ns, RCL_ROS_TIME);
    tf.transform.rotation.w = 1.;
    if (!buffer.setTransform(tf, "test")) {throw std::runtime_error("failed to insert transform");}
  };
  auto must_reject = [&](const std::string & reason) {
    try {
      tony_slam::requireTrackingTransform(buffer, pose, "map", now, .5, 1.);
    } catch (const nav2_core::PlannerException & error) {
      if (std::string(error.what()).find(reason) != std::string::npos) {return;}
      throw;
    }
    throw std::runtime_error("command was permitted despite " + reason);
  };
  map_transform(100, 0);
  must_reject("scan age");  // Same 65 s stale-cache symptom as on the robot.
  map_transform(165, 0);
  map_transform(166, 50000000);
  tony_slam::requireTrackingTransform(buffer, pose, "map", now, .5, 1.);
  pose.header.stamp = rclcpp::Time(164, 600000000, RCL_ROS_TIME);
  must_reject("now-stamp=0.600000 s");
  pose.header.stamp = rclcpp::Time(166, 0, RCL_ROS_TIME);
  must_reject("now-stamp=-0.800000 s");
  pose.header.stamp = rclcpp::Time(165, 100000000, RCL_ROS_TIME);
  buffer.clear();
  map_transform(166, 50000000);
  must_reject("Course TF:");  // Fresh transform but no sample for the odom reference time.
  geometry_msgs::msg::TransformStamped odom;
  odom.header.frame_id = "odom";
  odom.child_frame_id = "base_link";
  odom.header.stamp = pose.header.stamp;
  odom.transform.rotation.w = 1.;
  odom.transform.translation.x = 2.;
  buffer.setTransform(odom, "test");
  map_transform(165, 0);
  const auto refreshed = tony_slam::latestTrackingPose(buffer, "odom", "base_link", "map", now, .5, 1.);
  if (refreshed.header.stamp != odom.header.stamp || refreshed.pose.position.x != 2.) {
    throw std::runtime_error("did not use the measured pose");
  }
  try {
    tony_slam::latestTrackingPose(buffer, "odom", "base_link", "map", now + rclcpp::Duration::from_seconds(17.), .5, 1.);
    throw std::runtime_error("reused a stale transform as current");
  } catch (const nav2_core::PlannerException &) {}
  buffer.clear();
  buffer.setTransform(odom, "test");
  map_transform(100, 0);
  try {
    tony_slam::latestTrackingPose(buffer, "odom", "base_link", "map", now, .5, 1.);
    throw std::runtime_error("used fresh odometry without matching map TF");
  } catch (const nav2_core::PlannerException &) {}
  std::cout << "fresh coherent TF accepted; frozen, stale odom, and non-overlapping TF rejected\n";
}
