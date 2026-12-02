// Field-course BT clients: yield to the tree while DDS discovers a server or delivers a reply.
#include <algorithm>
#include <cmath>
#include <chrono>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include "behaviortree_cpp_v3/bt_factory.h"
#include "nav2_behavior_tree/plugins/action/back_up_action.hpp"
#include "nav2_behavior_tree/plugins/action/clear_costmap_service.hpp"
#include "nav2_behavior_tree/plugins/action/compute_path_to_pose_action.hpp"
#include "nav2_behavior_tree/plugins/action/follow_path_action.hpp"
#include "nav2_behavior_tree/plugins/action/spin_action.hpp"
#include "nav2_util/node_thread.hpp"
#include "nav2_util/robot_utils.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "std_msgs/msg/string.hpp"

namespace
{
using Status = BT::NodeStatus;
using Config = BT::NodeConfiguration;

// Keep servicing late replies even when the owning BT branch has already been halted.
struct RequestExecutor
{
  explicit RequestExecutor(const rclcpp::Node::SharedPtr & node)
  {
    group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor->add_callback_group(group, node->get_node_base_interface());
    thread = std::make_unique<nav2_util::NodeThread>(executor);
  }
  rclcpp::CallbackGroup::SharedPtr group;
  std::unique_ptr<nav2_util::NodeThread> thread;
};

class CourseRequest : public BT::StatefulActionNode
{
public:
  CourseRequest(const std::string & name, const Config & config, std::string event)
  : BT::StatefulActionNode(name, config),
    node_(config.blackboard->get<rclcpp::Node::SharedPtr>("node")),
    event_(std::move(event))
  {
    if (!config.blackboard->get("course_request_executor", executor_)) {
      executor_ = std::make_shared<RequestExecutor>(node_);
      config.blackboard->set("course_request_executor", executor_);
    }
    publisher_ = node_->create_publisher<std_msgs::msg::String>("/mission/bt_event", 20);
  }
protected:
  void waiting(bool value)
  {
    if (value == waiting_) {return;}
    waiting_ = value;
    std_msgs::msg::String message;
    message.data = event_ + (value ? ":pending" : ":ready");
    publisher_->publish(message);
  }

  void countRecovery()
  {
    int recoveries = 0;
    config().blackboard->get("number_recoveries", recoveries);
    config().blackboard->set("number_recoveries", recoveries + 1);
  }

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<RequestExecutor> executor_;
private:
  std::string event_;
  bool waiting_{false};
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
};

// The global filter already accounts for the footprint. Validate the remaining
// center samples on that final grid, using the same reference as Smac 2D.
class CoursePathStillFree : public CourseRequest
{
  using Grid = nav2_msgs::msg::Costmap;
public:
  CoursePathStillFree(const std::string & name, const Config & config)
  : CourseRequest(name, config, "path_map"), latest_(std::make_shared<Grid::ConstSharedPtr>()),
    tf_(config.blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer"))
  {
    rclcpp::SubscriptionOptions options;
    options.callback_group = executor_->group;
    sub_ = node_->create_subscription<Grid>("/global_costmap/costmap_raw",
      rclcpp::QoS(1).transient_local().reliable(),
      [slot = latest_](Grid::ConstSharedPtr msg) {std::atomic_store(slot.get(), msg);}, options);
  }
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<nav_msgs::msg::Path>("path"),
      BT::InputPort<bool>("allow_unknown", false, "Match global planner unknown traversal")};
  }
private:
  Status onStart() override {return onRunning();}
  Status onRunning() override
  {
    nav_msgs::msg::Path path;
    if (!getInput("path", path) || path.poses.empty()) {return Status::FAILURE;}
    auto grid = std::atomic_load(latest_.get());
    geometry_msgs::msg::PoseStamped base;
    if (!grid || !nav2_util::getCurrentPose(base, *tf_, path.header.frame_id, "base_link", 0.0)) {
      waiting(true);
      return Status::RUNNING;
    }
    waiting(false);
    const auto & m = grid->metadata;
    if (grid->header.frame_id != path.header.frame_id || m.resolution <= 0.0 ||
      grid->data.size() != static_cast<size_t>(m.size_x) * m.size_y) {return Status::FAILURE;}
    auto distance = [&](const auto & pose) {
      return std::hypot(pose.pose.position.x - base.pose.position.x,
                        pose.pose.position.y - base.pose.position.y);
    };
    auto nearest = std::min_element(path.poses.begin(), path.poses.end(),
      [&](const auto & a, const auto & b) {return distance(a) < distance(b);});
    const bool allow_unknown = getInput<bool>("allow_unknown").value();
    for (auto it = nearest; it != path.poses.end(); ++it) {
      const auto & p = it->pose.position;
      const double x = (p.x - m.origin.position.x) / m.resolution;
      const double y = (p.y - m.origin.position.y) / m.resolution;
      if (!(x >= 0 && y >= 0 && x < m.size_x && y < m.size_y)) {return Status::FAILURE;}
      const auto cost = grid->data[static_cast<size_t>(y) * m.size_x + static_cast<size_t>(x)];
      if (cost >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE &&
        !(allow_unknown && cost == nav2_costmap_2d::NO_INFORMATION)) {
        RCLCPP_INFO(node_->get_logger(), "Remaining center path blocked at (%.3f, %.3f); replanning", p.x, p.y);
        return Status::FAILURE;
      }
    }
    return Status::SUCCESS;
  }
  void onHalted() override {waiting(false);}
  std::shared_ptr<Grid::ConstSharedPtr> latest_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  rclcpp::Subscription<Grid>::SharedPtr sub_;
};

template<class Action>
class CourseAction : public CourseRequest
{
  using Client = rclcpp_action::Client<Action>;
  using Handle = typename Client::GoalHandle;
  using HandlePtr = typename Handle::SharedPtr;
  using Result = typename Handle::WrappedResult;

  struct Request
  {
    std::mutex mutex;
    bool answered{false};
    bool halted{false};
    HandlePtr handle;
    std::optional<Result> result;
  };

public:
  CourseAction(const std::string & name, const Config & config, std::string action)
  : CourseRequest(name, config, action + "_reply")
  {
    getInput("server_name", action);
    // The blackboard also owns the client so a late acceptance can still be
    // canceled if a new tree replaces the old one in the same navigator.
    const std::string key = std::string("course_action_client:") + typeid(Action).name() + ":" + action;
    if (!config.blackboard->get(key, client_)) {
      client_ = rclcpp_action::create_client<Action>(node_, action, executor_->group);
      config.blackboard->set(key, client_);
    }
  }

protected:
  using Goal = typename Action::Goal;
  const Goal & sentGoal() const {return sent_;}
  virtual bool readGoal(Goal & goal) = 0;
  virtual void starting() {}
  virtual bool tracksUpdates() const {return false;}
  virtual bool acceptedResult(const Result & result) const {
    return result.code == rclcpp_action::ResultCode::SUCCEEDED ||
           result.code == rclcpp_action::ResultCode::CANCELED;
  }
  virtual void setResult(const Result *) {}

private:
  static void cancel(const typename Client::SharedPtr & client, const HandlePtr & handle)
  {
    if (!client || !handle) {return;}
    try {
      client->async_cancel_goal(handle);
    } catch (const rclcpp_action::exceptions::UnknownGoalHandleError &) {
      // The result arrived first.
    }
  }

  void send(const Goal & goal)
  {
    pending_ = std::make_shared<Request>();
    typename Client::SendGoalOptions options;
    options.goal_response_callback = [request = pending_, client = std::weak_ptr<Client>(client_)](
      HandlePtr handle) {
        {
          std::lock_guard<std::mutex> lock(request->mutex);
          request->answered = true;
          request->handle = handle;
          if (!request->halted) {return;}
        }
        cancel(client.lock(), handle);
      };
    options.result_callback = [weak = std::weak_ptr<Request>(pending_)](const Result & result) {
        if (auto request = weak.lock()) {
          std::lock_guard<std::mutex> lock(request->mutex);
          request->result = result;
        }
      };
    client_->async_send_goal(goal, options);
    sent_ = goal;
  }

  Status onStart() override
  {
    starting();
    return onRunning();
  }

  Status onRunning() override
  {
    if (pending_) {
      bool accepted;
      {
        std::lock_guard<std::mutex> lock(pending_->mutex);
        if (!pending_->answered) {waiting(true); return Status::RUNNING;}
        accepted = static_cast<bool>(pending_->handle);
      }
      waiting(false);
      if (!accepted) {
        setResult(nullptr);
        onHalted();
        return Status::FAILURE;
      }
      active_ = std::move(pending_);
    }

    if (active_) {
      std::optional<Result> result;
      {
        std::lock_guard<std::mutex> lock(active_->mutex);
        result = active_->result;
      }
      if (result) {
        setResult(&*result);
        active_.reset();
        return acceptedResult(*result) ? Status::SUCCESS : Status::FAILURE;
      }
      if (!tracksUpdates()) {return Status::RUNNING;}
    }

    Goal desired;
    if (!readGoal(desired)) {
      setResult(nullptr);
      onHalted();
      return Status::FAILURE;
    }
    if (!active_ || desired != sent_) {
      if (!client_->action_server_is_ready()) {waiting(true); return Status::RUNNING;}
      send(desired);
    }
    return Status::RUNNING;
  }

  void onHalted() override
  {
    waiting(false);
    for (const auto & request : {active_, pending_}) {
      if (!request) {continue;}
      HandlePtr handle;
      {
        std::lock_guard<std::mutex> lock(request->mutex);
        request->halted = true;
        handle = request->handle;
      }
      cancel(client_, handle);
    }
    pending_.reset();
    active_.reset();
    setResult(nullptr);
  }

  typename Client::SharedPtr client_;
  Goal sent_;
  std::shared_ptr<Request> pending_, active_;
};

class CourseComputePathToPose : public CourseAction<nav2_msgs::action::ComputePathToPose>
{
public:
  CourseComputePathToPose(const std::string & name, const Config & config)
  : CourseAction(name, config, "compute_path_to_pose") {}
  static BT::PortsList providedPorts()
  {
    auto ports = nav2_behavior_tree::ComputePathToPoseAction::providedPorts();
    ports.insert(BT::InputPort<bool>("exact_goal", false, "Preserve the requested pose inside the goal cell"));
    return ports;
  }
private:
  bool readGoal(Goal & goal) override
  {
    getInput("planner_id", goal.planner_id);
    goal.use_start = static_cast<bool>(getInput("start", goal.start));
    return static_cast<bool>(getInput("goal", goal.goal));
  }
  using PlanResult = rclcpp_action::ClientGoalHandle<nav2_msgs::action::ComputePathToPose>::WrappedResult;
  bool acceptedResult(const PlanResult & result) const override
  {
    return result.code == rclcpp_action::ResultCode::SUCCEEDED && result.result &&
           !result.result->path.poses.empty() &&
           (!getInput<bool>("exact_goal").value() ||
           result.result->path.header.frame_id == sentGoal().goal.header.frame_id);
  }
  void setResult(const PlanResult * result) override
  {
    if (result && acceptedResult(*result)) {
      auto path = result->result->path;
      // GridBased plans to the centre of the requested cell, or returns the
      // start pose if both poses share that cell. Keep the collision-checked
      // grid path and finish inside that same cell at the vision target.
      if (getInput<bool>("exact_goal").value()) {
        auto end = sentGoal().goal;
        end.header = path.header;
        if (path.poses.back().pose.position == end.pose.position) {
          path.poses.back() = end;
        } else {
          path.poses.push_back(end);
        }
      }
      setOutput("path", path);
    } else {
      setOutput("path", nav_msgs::msg::Path{});
    }
  }
};

class CourseFollowPath : public CourseAction<nav2_msgs::action::FollowPath>
{
public:
  CourseFollowPath(const std::string & name, const Config & config)
  : CourseAction(name, config, "follow_path") {}
  static BT::PortsList providedPorts()
  {
    auto ports = nav2_behavior_tree::FollowPathAction::providedPorts();
    ports.insert(BT::InputPort<bool>("latest_goal_tf", false, "Compare the endpoint using current TF"));
    return ports;
  }
private:
  bool tracksUpdates() const override {return true;}
  bool readGoal(Goal & goal) override
  {
    getInput("controller_id", goal.controller_id);
    getInput("goal_checker_id", goal.goal_checker_id);
    if (!getInput("path", goal.path)) {return false;}
    bool latest_goal_tf = false;
    getInput("latest_goal_tf", latest_goal_tf);
    if (latest_goal_tf && !goal.path.poses.empty()) {
      // Humble's controller copies this stamp into end_pose_, even minutes later.
      // Zero requests the latest transform, whose age TimeCheckedRPP verifies.
      goal.path.poses.back().header.stamp = builtin_interfaces::msg::Time{};
    }
    return true;
  }
};

class CourseSpin : public CourseAction<nav2_msgs::action::Spin>
{
public:
  CourseSpin(const std::string & name, const Config & config) : CourseAction(name, config, "spin") {}
  static BT::PortsList providedPorts() {return nav2_behavior_tree::SpinAction::providedPorts();}
private:
  void starting() override
  {
    bool recovery = true;
    getInput("is_recovery", recovery);
    if (recovery) {countRecovery();}
  }
  bool readGoal(Goal & goal) override
  {
    double distance, allowance;
    if (!getInput("spin_dist", distance) || !getInput("time_allowance", allowance)) {return false;}
    goal.target_yaw = distance;
    goal.time_allowance = rclcpp::Duration::from_seconds(allowance);
    return true;
  }
};

class CourseBackUp : public CourseAction<nav2_msgs::action::BackUp>
{
public:
  CourseBackUp(const std::string & name, const Config & config) : CourseAction(name, config, "backup") {}
  static BT::PortsList providedPorts() {return nav2_behavior_tree::BackUpAction::providedPorts();}
private:
  void starting() override {countRecovery();}
  bool readGoal(Goal & goal) override
  {
    double speed, allowance;
    if (!getInput("backup_dist", goal.target.x) || !getInput("backup_speed", speed) ||
      !getInput("time_allowance", allowance)) {return false;}
    goal.speed = speed;
    goal.time_allowance = rclcpp::Duration::from_seconds(allowance);
    return true;
  }
};

class CourseClearCostmap : public CourseRequest
{
  using Service = nav2_msgs::srv::ClearEntireCostmap;
public:
  CourseClearCostmap(const std::string & name, const Config & config, std::string event)
  : CourseRequest(name, config, std::move(event))
  {
    std::string service;
    if (!getInput("service_name", service)) {throw BT::RuntimeError("Missing costmap service name");}
    client_ = node_->create_client<Service>(service, rclcpp::ServicesQoS().get_rmw_qos_profile(), executor_->group);
  }
  static BT::PortsList providedPorts() {return nav2_behavior_tree::ClearEntireCostmapService::providedPorts();}
private:
  Status onStart() override
  {
    countRecovery();
    return onRunning();
  }
  Status onRunning() override
  {
    if (!request_id_) {
      if (!client_->service_is_ready()) {waiting(true); return Status::RUNNING;}
      auto sent = client_->async_send_request(std::make_shared<Service::Request>());
      request_id_ = sent.request_id;
      future_ = sent.share();
    }
    if (future_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
      waiting(true);
      return Status::RUNNING;
    }
    future_.get();
    request_id_.reset();
    waiting(false);
    return Status::SUCCESS;
  }
  void onHalted() override
  {
    waiting(false);
    if (request_id_) {client_->remove_pending_request(*request_id_);}
    request_id_.reset();
  }
  rclcpp::Client<Service>::SharedPtr client_;
  std::optional<int64_t> request_id_;
  rclcpp::Client<Service>::SharedFuture future_;
};
}

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<CourseComputePathToPose>("CourseComputePathToPose");
  factory.registerNodeType<CoursePathStillFree>("CoursePathStillFree");
  factory.registerNodeType<CourseFollowPath>("CourseFollowPath");
  factory.registerNodeType<CourseSpin>("CourseSpin");
  factory.registerNodeType<CourseBackUp>("CourseBackUp");
  factory.registerBuilder<CourseClearCostmap>("CourseClearLocal", [](const std::string & name, const Config & config) {
      return std::make_unique<CourseClearCostmap>(name, config, "local_clear_reply");
    });
  factory.registerBuilder<CourseClearCostmap>("CourseClearGlobal", [](const std::string & name, const Config & config) {
      return std::make_unique<CourseClearCostmap>(name, config, "global_clear_reply");
    });
}
