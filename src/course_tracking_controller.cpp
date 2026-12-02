#include "course_tracking_tf.hpp"

#include "nav2_regulated_pure_pursuit_controller/regulated_pure_pursuit_controller.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "std_msgs/msg/string.hpp"

namespace tony_slam
{
class TimeCheckedRPP : public nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override
  {
    RegulatedPurePursuitController::configure(parent, name, std::move(tf), std::move(costmap));
    auto node = parent.lock();
    timing_ = node->create_publisher<std_msgs::msg::String>("/course/controller_timing", 1);
    const auto key = name + ".localization_tf_stamp_lead";
    if (!node->has_parameter(key)) {node->declare_parameter(key, 0.0);}
    stamp_lead_ = node->get_parameter(key).as_double();
  }

  void activate() override
  {
    RegulatedPurePursuitController::activate();
    timing_->on_activate();
    report("");
  }

  void deactivate() override
  {
    timing_->on_deactivate();
    RegulatedPurePursuitController::deactivate();
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * checker) override
  {
    const auto now = clock_->now();
    auto tracking_pose = pose;
    try {
      requireTrackingTransform(*tf_, pose, global_plan_.header.frame_id, now,
        costmap_ros_->getTransformTolerance(), stamp_lead_);
    } catch (const nav2_core::PlannerException & error) {
      try {
        tracking_pose = latestTrackingPose(*tf_, pose.header.frame_id, costmap_ros_->getBaseFrameID(),
          global_plan_.header.frame_id, now, costmap_ros_->getTransformTolerance(), stamp_lead_);
      } catch (const nav2_core::PlannerException & retry) {
        const auto detail = std::string(error.what()) + "; latest sample: " + retry.what();
        report(detail);
        RCLCPP_WARN_THROTTLE(logger_, *clock_, 1000, "%s", detail.c_str());
        geometry_msgs::msg::TwistStamped stopped;
        stopped.header.frame_id = costmap_ros_->getBaseFrameID();
        stopped.header.stamp = now;
        return stopped;
      }
    }
    if (holding_) {report("");}
    return RegulatedPurePursuitController::computeVelocityCommands(tracking_pose, velocity, checker);
  }

private:
  void report(const std::string & detail)
  {
    std_msgs::msg::String status;
    status.data = detail;
    holding_ = !detail.empty();
    timing_->publish(status);
  }

  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::String>::SharedPtr timing_;
  bool holding_{false};
  double stamp_lead_{0.0};
};
}  // namespace tony_slam

PLUGINLIB_EXPORT_CLASS(tony_slam::TimeCheckedRPP, nav2_core::Controller)
