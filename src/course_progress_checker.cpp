#include <cmath>
#include "nav2_core/progress_checker.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace tony_slam
{
// A stationary base is expected during traffic holds and visual operations.
// The course owns completion, while Nav2 still reports planning/control errors.
class CourseProgressChecker : public nav2_core::ProgressChecker
{
public:
  void initialize(const rclcpp_lifecycle::LifecycleNode::WeakPtr &, const std::string &) override {}
  void reset() override {}
  bool check(geometry_msgs::msg::PoseStamped & pose) override
  {
    return std::isfinite(pose.pose.position.x) && std::isfinite(pose.pose.position.y);
  }
};
}  // namespace tony_slam
PLUGINLIB_EXPORT_CLASS(tony_slam::CourseProgressChecker, nav2_core::ProgressChecker)
