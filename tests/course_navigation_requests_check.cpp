// Integration check against real ROS action/service transports and the loaded field BT plugin.
#include <atomic>
#include <chrono>
#include <functional>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <type_traits>

#include "behaviortree_cpp_v3/bt_factory.h"
#include "nav2_behavior_tree/bt_conversions.hpp"
#include "nav2_msgs/action/back_up.hpp"
#include "nav2_msgs/action/compute_path_to_pose.hpp"
#include "nav2_msgs/action/follow_path.hpp"
#include "nav2_msgs/action/spin.hpp"
#include "nav2_msgs/srv/clear_entire_costmap.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "tf2_ros/buffer.h"
#include "nav2_util/node_thread.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace
{
using namespace std::chrono_literals;
using Status = BT::NodeStatus;
using Plan = nav2_msgs::action::ComputePathToPose;
using Follow = nav2_msgs::action::FollowPath;
using Clear = nav2_msgs::srv::ClearEntireCostmap;

void require(bool ok, const std::string & detail)
{
  if (!ok) {throw std::runtime_error(detail);}
}

void wait_until(const std::function<bool()> & done, const std::string & description)
{
  auto deadline = std::chrono::steady_clock::now() + 5s;
  while (!done()) {
    require(std::chrono::steady_clock::now() < deadline, description);
    std::this_thread::sleep_for(5ms);
  }
}

// Withhold the reply until after the BT has ticked past its configured timeout.
struct DelayedPeer
{
  std::atomic<int> requests{0};
  std::atomic<bool> release{false};
  void delay()
  {
    ++requests;
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while (!release && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(2ms);
    }
  }
};

enum class Outcome {succeed, empty_path, abort, reject, wait_for_cancel};

template<class Action>
class ActionPeer : public DelayedPeer
{
public:
  ActionPeer(rclcpp::Node::SharedPtr node, const std::string & name)
  {
    server_ = rclcpp_action::create_server<Action>(
      node, name,
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const typename Action::Goal>) {
        delay();
        return outcome == Outcome::reject ? rclcpp_action::GoalResponse::REJECT :
               rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this](std::shared_ptr<rclcpp_action::ServerGoalHandle<Action>>) {
        ++cancel_requests;
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](std::shared_ptr<rclcpp_action::ServerGoalHandle<Action>> handle) {
        auto result = std::make_shared<typename Action::Result>();
        if constexpr (std::is_same_v<Action, Plan>) {
          result->path.header.frame_id = "map";
          if (outcome != Outcome::empty_path) {
            auto goal = handle->get_goal()->goal;
            if (grid_goal) {goal.pose.position.x -= .012;}
            result->path.poses.push_back(goal);
          }
        } else if constexpr (std::is_same_v<Action, Follow>) {
          const auto & path = handle->get_goal()->path;
          last_endpoint_stamp = path.poses.empty() ? -1 : path.poses.back().header.stamp.sec;
        }
        if (outcome == Outcome::abort) {handle->abort(result);}
        else if (outcome == Outcome::wait_for_cancel) {active_ = handle;}
        else {handle->succeed(result);}
      });
  }
  std::atomic<Outcome> outcome{Outcome::succeed};
  std::atomic<int> cancel_requests{0};
  std::atomic<int> last_endpoint_stamp{-1};
  std::atomic<bool> grid_goal{false};
private:
  typename rclcpp_action::Server<Action>::SharedPtr server_;
  std::shared_ptr<rclcpp_action::ServerGoalHandle<Action>> active_;
};

void exercise(
  BT::BehaviorTreeFactory & factory, BT::Blackboard::Ptr board, const std::string & leaf,
  DelayedPeer & peer, Status expected, bool halt_during_ack = false)
{
  auto tree = factory.createTreeFromText(
    "<root main_tree_to_execute='T'><BehaviorTree ID='T'>" + leaf + "</BehaviorTree></root>", board);
  const int previous = peer.requests;
  peer.release = false;
  require(tree.tickRoot() == Status::RUNNING, "submission did not return RUNNING: " + leaf);
  wait_until([&]() {
    require(tree.tickRoot() == Status::RUNNING, "discovery or delayed request failed: " + leaf);
    return peer.requests > previous;
  }, "server did not receive " + leaf);

  // The blackboard's ordinary 20 ms reply timeout expires before these ticks.
  std::this_thread::sleep_for(45ms);
  for (int i = 0; i < 5; ++i) {
    require(tree.tickRoot() == Status::RUNNING, "late reply terminated or blocked " + leaf);
    std::this_thread::sleep_for(5ms);
  }
  if (halt_during_ack) {
    tree.haltTree();
    peer.release = true;
    std::this_thread::sleep_for(350ms);
  } else {
    peer.release = true;
    Status status = Status::RUNNING;
    wait_until([&]() {status = tree.tickRoot(); return status != Status::RUNNING;},
      "no terminal result for " + leaf);
    require(status == expected, "wrong result for " + leaf);
  }
  require(peer.requests == previous + 1, "duplicate request to " + leaf);
  std::cout << "PASS " << leaf << (halt_during_ack ? " [halt during ack]" : "") << std::endl;
}

// Start the action server only after several ticks with the server absent.
void check_late_discovery(BT::BehaviorTreeFactory & factory, BT::Blackboard::Ptr board,
  const rclcpp::Node::SharedPtr & server)
{
  auto tree = factory.createTreeFromText(
    "<root main_tree_to_execute='T'><BehaviorTree ID='T'>"
    "<CourseBackUp server_name='late_backup' backup_dist='.1' backup_speed='.04'/>"
    "</BehaviorTree></root>", board);
  for (int i = 0; i < 8; ++i) {
    require(tree.tickRoot() == Status::RUNNING, "undiscovered BackUp server terminated the task");
    std::this_thread::sleep_for(10ms);
  }
  ActionPeer<nav2_msgs::action::BackUp> late(server, "late_backup");
  late.release = true;
  Status status;
  wait_until([&]() {status = tree.tickRoot(); return status != Status::RUNNING;},
    "newly discovered server never received the goal");
  require(status == Status::SUCCESS && late.requests == 1, "late-discovered action did not complete");
  std::cout << "PASS BackUp server started after the first BT ticks" << std::endl;
}

void check_remaining_path(BT::BehaviorTreeFactory & factory, BT::Blackboard::Ptr board,
  const rclcpp::Node::SharedPtr & server)
{
  auto tf = std::make_shared<tf2_ros::Buffer>(server->get_clock());
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "map";
  transform.child_frame_id = "base_link";
  transform.transform.translation.x = 1.5;
  transform.transform.rotation.w = 1.0;
  tf->setTransform(transform, "test", true);
  board->set("tf_buffer", tf);
  auto pub = server->create_publisher<nav2_msgs::msg::Costmap>(
    "/global_costmap/costmap_raw", rclcpp::QoS(1).transient_local().reliable());
  nav_msgs::msg::Path path;
  path.header.frame_id = "map";
  for (double x : {0.5, 1.5, 2.5}) {
    geometry_msgs::msg::PoseStamped pose;
    pose.pose.position.x = x;
    path.poses.push_back(pose);
  }
  board->set("path", path);
  auto tree = factory.createTreeFromText(
    "<root main_tree_to_execute='T'><BehaviorTree ID='T'>"
    "<CoursePathStillFree path='{path}'/></BehaviorTree></root>", board);
  nav2_msgs::msg::Costmap map;
  map.header.frame_id = "map";
  map.metadata.resolution = 1.;
  map.metadata.size_x = 3;
  map.metadata.size_y = 1;
  map.data = {254, 0, 0};
  pub->publish(map);
  auto status = [&]() {tree.haltTree(); return tree.tickRoot();};
  wait_until([&]() {return status() == Status::SUCCESS;}, "passed obstacle triggered replan");
  map.data[2] = 255;
  pub->publish(map);
  wait_until([&]() {return status() == Status::FAILURE;}, "known-only path allowed unknown");
  tree = factory.createTreeFromText(
    "<root main_tree_to_execute='T'><BehaviorTree ID='T'>"
    "<CoursePathStillFree path='{path}' allow_unknown='true'/></BehaviorTree></root>", board);
  wait_until([&]() {return status() == Status::SUCCESS;}, "exploration path rejected unknown");
  map.data[2] = 254;
  pub->publish(map);
  wait_until([&]() {return status() == Status::FAILURE;}, "new obstacle ahead did not trigger replan");
}

int check(const std::string & plugin)
{
  auto server = std::make_shared<rclcpp::Node>("course_bt_test_server");
  auto node = std::make_shared<rclcpp::Node>("course_bt_test_client");
  ActionPeer<Plan> planner(server, "compute_path_to_pose");
  ActionPeer<Follow> controller(server, "follow_path");
  ActionPeer<nav2_msgs::action::Spin> spin(server, "spin");
  ActionPeer<nav2_msgs::action::BackUp> backup(server, "backup");
  DelayedPeer clear_peer;
  auto clear = server->create_service<Clear>("probe_clear",
    [&](const Clear::Request::SharedPtr, Clear::Response::SharedPtr) {clear_peer.delay();});
  nav2_util::NodeThread worker(server);
  BT::BehaviorTreeFactory factory;
  factory.registerFromPlugin(plugin);

  auto board = BT::Blackboard::create();
  board->set("node", node);
  board->set("bt_loop_duration", 10ms);
  board->set("server_timeout", 20ms);
  board->set("wait_for_service_timeout", 5'000ms);
  board->set("number_recoveries", 0);
  geometry_msgs::msg::PoseStamped goal;
  goal.header.frame_id = "map";
  goal.header.stamp.sec = 123;
  goal.pose.position.x = 2.75;
  goal.pose.orientation.w = 1;
  board->set("goal", goal);

  const std::string plan = "<CourseComputePathToPose goal='{goal}' path='{path}' planner_id='GridBased'/>";
  const std::string follow = "<CourseFollowPath path='{path}' controller_id='FollowPath'/>";
  exercise(factory, board, plan, planner, Status::SUCCESS);
  const auto path = board->get<nav_msgs::msg::Path>("path");
  require(path.header.frame_id == "map" && path.poses.size() == 1 && path.poses[0] == goal,
    "planner result did not reach the path blackboard");
  exercise(factory, board, follow, controller, Status::SUCCESS);
  require(controller.last_endpoint_stamp == 123, "ordinary FollowPath altered the endpoint stamp");
  exercise(factory, board,
    "<CourseFollowPath path='{path}' controller_id='FollowPath' latest_goal_tf='true'/>",
    controller, Status::SUCCESS);
  require(controller.last_endpoint_stamp == 0, "real FollowPath did not request current TF");
  require(board->get<nav_msgs::msg::Path>("path").poses.back().header.stamp.sec == 123,
    "FollowPath altered the original global plan");
  planner.grid_goal = true;
  exercise(factory, board,
    "<CourseComputePathToPose goal='{goal}' path='{path}' planner_id='GridBased' exact_goal='true'/>",
    planner, Status::SUCCESS);
  const auto exact = board->get<nav_msgs::msg::Path>("path");
  require(exact.poses.size() == 2 &&
    exact.poses.front().pose.position.x == goal.pose.position.x - .012 &&
    exact.poses.back().pose == goal.pose, "precision goal was snapped to the grid centre");
  planner.grid_goal = false;
  exercise(factory, board, "<CourseSpin spin_dist='.35' time_allowance='0'/>", spin, Status::SUCCESS);
  exercise(factory, board, "<CourseBackUp backup_dist='.1' backup_speed='.04' time_allowance='0'/>",
    backup, Status::SUCCESS);
  for (std::string name : {"CourseClearGlobal", "CourseClearLocal"}) {
    exercise(factory, board, "<" + name + " service_name='probe_clear'/>", clear_peer, Status::SUCCESS);
  }
  exercise(factory, board, "<CourseClearLocal service_name='probe_clear'/>", clear_peer, Status::IDLE, true);

  check_remaining_path(factory, board, server);
  check_late_discovery(factory, board, server);
  planner.outcome = Outcome::empty_path;
  exercise(factory, board, plan, planner, Status::FAILURE);
  require(board->get<nav_msgs::msg::Path>("path").poses.empty(), "empty plan did not clear path");
  planner.outcome = Outcome::reject;
  exercise(factory, board, plan, planner, Status::FAILURE);
  controller.outcome = Outcome::abort;
  exercise(factory, board, follow, controller, Status::FAILURE);
  controller.outcome = Outcome::wait_for_cancel;
  exercise(factory, board, follow, controller, Status::IDLE, true);
  wait_until([&]() {return controller.cancel_requests == 1;}, "late-accepted action escaped cancellation");
  return 0;
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc != 2) {return 2;}
  rclcpp::init(argc, argv);
  int result = 1;
  try {result = check(argv[1]);}
  catch (const std::exception & e) {std::cerr << e.what() << std::endl;}
  rclcpp::shutdown();
  return result;
}
