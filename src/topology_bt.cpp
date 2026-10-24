// Thin mission-state bridge; planning, control and recovery actions stay in Nav2.
#include <chrono>
#include <string>
#include "behaviortree_cpp_v3/bt_factory.h"
#include "behaviortree_cpp_v3/decorator_node.h"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/u_int8.hpp"
#include "std_msgs/msg/string.hpp"

class TopologyGuard : public BT::DecoratorNode
{
public:
  TopologyGuard(const std::string & name, const BT::NodeConfiguration & config)
  : BT::DecoratorNode(name, config)
  {
    node_ = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
    group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    executor_.add_callback_group(group_, node_->get_node_base_interface());
    rclcpp::SubscriptionOptions options; options.callback_group = group_;
    sub_ = node_->create_subscription<std_msgs::msg::UInt8>("/mission/control", 1,
      [this](std_msgs::msg::UInt8::SharedPtr msg) {
        flags_ = msg->data; received_ = std::chrono::steady_clock::now();
      }, options);
    pub_ = node_->create_publisher<std_msgs::msg::String>("/mission/bt_event", 20);
    getInput("mode", mode_);
  }
  static BT::PortsList providedPorts() {return {BT::InputPort<std::string>("mode")};}
  void halt() override
  {
    if (started_) {emit("halt");}
    started_ = finished_ = false;
    BT::DecoratorNode::halt();
  }
private:
  void emit(const std::string & event)
  {
    std_msgs::msg::String msg; msg.data = mode_+":"+event; pub_->publish(msg);
  }
  BT::NodeStatus tick() override
  {
    executor_.spin_some();
    const unsigned bit = mode_ == "navigate" ? 1 : mode_ == "observe" ? 2 : mode_ == "backup" ? 4 : 16;
    const bool fresh = std::chrono::steady_clock::now()-received_ < std::chrono::milliseconds(800);
    if (!fresh || !(flags_ & bit)) {
      if (started_) {halt();}
      return BT::NodeStatus::FAILURE;
    }
    if (!started_) {started_ = true; emit("start");}
    if (finished_) {return BT::NodeStatus::RUNNING;}
    const auto state = child_node_->executeTick();
    if (state == BT::NodeStatus::SUCCESS) {
      emit("success");
      if (mode_ == "navigate" && (flags_ & 8)) {return BT::NodeStatus::SUCCESS;}
      // An intermediate endpoint or observation is not the mission's end.
      // Navigation is ticked again with the next rolling path; recovery awaits
      // a fresh permission decision instead of repeating unboundedly.
      if (mode_ != "navigate") {finished_ = true;}
      else {child_node_->halt();}
      return BT::NodeStatus::RUNNING;
    }
    if (state == BT::NodeStatus::FAILURE) {emit("failure"); finished_ = true;}
    return state;
  }
  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
  std::chrono::steady_clock::time_point received_{};
  unsigned flags_{0}; std::string mode_;
  bool started_{false}, finished_{false};
};

BT_REGISTER_NODES(factory) {factory.registerNodeType<TopologyGuard>("TopologyGuard");}
