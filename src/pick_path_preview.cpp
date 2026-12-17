// Read-only straight insertion preview in a copy of the current MoveIt scene.
#include <moveit/moveit_cpp/moveit_cpp.h>
#include <moveit/move_group/move_group_capability.h>
#include <moveit/planning_scene_monitor/planning_scene_monitor.h>
#include <moveit/robot_state/cartesian_interpolator.h>
#include <moveit/robot_state/conversions.h>
#include <moveit_msgs/srv/get_cartesian_path.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

namespace tony_slam
{
class PickPathPreview : public move_group::MoveGroupCapability
{
  using Service = moveit_msgs::srv::GetCartesianPath;
  using Codes = moveit_msgs::msg::MoveItErrorCodes;
public:
  PickPathPreview() : MoveGroupCapability("PickPathPreview") {}
  void initialize() override
  {
    service_ = context_->moveit_cpp_->getNode()->create_service<Service>(
        "/course/preview_insertion", std::bind(&PickPathPreview::preview, this,
                                               std::placeholders::_1, std::placeholders::_2));
  }
private:
  void preview(const Service::Request::SharedPtr req, Service::Response::SharedPtr res)
  {
    res->error_code.val = Codes::INVALID_MOTION_PLAN;
    if (req->header.frame_id != "base_link" || req->group_name != "arm" ||
        req->link_name != "px100/ee_gripper_link" || req->waypoints.size() != 1 ||
        !req->avoid_collisions || !(req->max_step > 0.0))
      return;
    // Humble's older MoveIt also supports cloning under the monitor read lock.
    planning_scene::PlanningScenePtr scene;
    {
      planning_scene_monitor::LockedPlanningSceneRO locked(context_->planning_scene_monitor_);
      if (!locked)
        return;
      scene = planning_scene::PlanningScene::clone(locked);
    }
    scene->getWorldNonConst()->removeObject("field_pregrasp_boundary");
    auto state = scene->getCurrentState();
    moveit::core::robotStateMsgToRobotState(req->start_state, state, false);
    state.update();
    auto group = state.getJointModelGroup(req->group_name);
    auto link = state.getLinkModel(req->link_name);
    if (!group || !link || !state.satisfiesBounds(group) || scene->isStateColliding(state, "arm"))
      return;
    Eigen::Isometry3d goal;
    tf2::fromMsg(req->waypoints.front(), goal);
    goal = state.getGlobalLinkTransform("base_link") * goal;
    std::string reason = "no valid IK solution";
    auto valid = [&](moveit::core::RobotState* s, const moveit::core::JointModelGroup* g, const double* q) {
      s->setJointGroupPositions(g, q);
      s->update();
      if (!s->satisfiesBounds(g)) {
        reason = "joint limit";
        return false;
      }
      collision_detection::CollisionRequest request;
      collision_detection::CollisionResult result;
      request.group_name = "arm";
      request.contacts = true;
      request.max_contacts = 1;
      scene->checkCollision(request, result, *s);
      if (!result.contacts.empty()) {
        const auto& pair = result.contacts.begin()->first;
        reason = pair.first + " / " + pair.second;
      }
      return !result.collision;
    };
    std::vector<moveit::core::RobotStatePtr> path;
    res->fraction = moveit::core::CartesianInterpolator::computeCartesianPath(
        &state, group, path, link, goal, true, moveit::core::MaxEEFStep(req->max_step),
        moveit::core::JumpThreshold(), valid);
    if (res->fraction < 1.0) {
      const auto& end = path.empty() ? state : *path.back();
      const auto& tip = end.getGlobalLinkTransform(link);
      RCLCPP_WARN(context_->moveit_cpp_->getNode()->get_logger(),
                  "Insertion preview %.1f%%, last TCP (%.4f, %.4f, %.4f), remaining %.1f mm, IK diagnostic: %s",
                  100 * res->fraction, tip.translation().x(), tip.translation().y(), tip.translation().z(),
                  1000 * (goal.translation() - tip.translation()).norm(), reason.c_str());
    }
    res->error_code.val = Codes::SUCCESS;
  }
  rclcpp::Service<Service>::SharedPtr service_;
};
}
PLUGINLIB_EXPORT_CLASS(tony_slam::PickPathPreview, move_group::MoveGroupCapability)
