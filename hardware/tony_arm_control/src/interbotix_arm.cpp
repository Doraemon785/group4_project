// Thin position interface to the original Interbotix SDK. Trajectories,
// following tolerances and hold positions belong to the official JTC.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <mutex>
#include <thread>
#include <hardware_interface/system_interface.hpp>
#include <interbotix_xs_msgs/msg/joint_group_command.hpp>
#include <interbotix_xs_msgs/msg/joint_single_command.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace tony_arm_control {
using Callback = hardware_interface::CallbackReturn;
using Clock = std::chrono::steady_clock;

class InterbotixArmSystem : public hardware_interface::SystemInterface {
public:
  ~InterbotixArmSystem() override {
    if (executor_) executor_->cancel();
    if (thread_.joinable()) thread_.join();
  }
  Callback on_init(const hardware_interface::HardwareInfo & info) override {
    if (SystemInterface::on_init(info) != Callback::SUCCESS) return Callback::ERROR;
    if (info.joints.size() != names_.size()) return Callback::ERROR;
    try {
      for (size_t i = 0; i < names_.size(); ++i) {
        const auto & joint = info.joints[i];
        if (joint.name != names_[i] || joint.command_interfaces.size() != 1 ||
            joint.command_interfaces[0].name != "position" ||
            joint.state_interfaces.size() != 1 || joint.state_interfaces[0].name != "position")
          return Callback::ERROR;
        lower_[i] = std::stod(joint.parameters.at("lower"));
        upper_[i] = std::stod(joint.parameters.at("upper"));
        if (!std::isfinite(lower_[i]) || !std::isfinite(upper_[i]) || lower_[i] >= upper_[i])
          return Callback::ERROR;
      }
      feedback_timeout_ = std::stod(info.hardware_parameters.at("feedback_timeout"));
      if (!std::isfinite(feedback_timeout_) || feedback_timeout_ <= 0) return Callback::ERROR;
    } catch (const std::exception &) { return Callback::ERROR; }
    node_ = std::make_shared<rclcpp::Node>(
      "arm_sdk_interface", rclcpp::NodeOptions().use_global_arguments(false));
    commands_.fill(std::numeric_limits<double>::quiet_NaN());
    last_sent_ = commands_;
    command_pub_ = node_->create_publisher<interbotix_xs_msgs::msg::JointGroupCommand>(
      "/px100/commands/joint_group", 1);
    single_pub_ = node_->create_publisher<interbotix_xs_msgs::msg::JointSingleCommand>(
      "/px100/commands/joint_single", 1);
    sent_pub_ = node_->create_publisher<sensor_msgs::msg::JointState>(
      "/arm_real/commanded_joint_states", rclcpp::QoS(1).transient_local());
    rebase_service_ = node_->create_service<std_srvs::srv::Trigger>(
      "/arm_real/initialize_supported_pose", [this](
        const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr response) {
        std::lock_guard<std::mutex> lock(mutex_);
        response->success = !fault_latched_ && fresh() &&
          std::none_of(active_.begin(), active_.end(), [](bool v) { return v; }) &&
          within(feedback_);
        if (response->success) {
          // Explicit supported-pose preparation only. No SDK write here.
          positions_ = commands_ = feedback_;
          last_sent_.fill(std::numeric_limits<double>::quiet_NaN());
        }
        response->message = response->success ? "Command cache initialized; no motor write" :
          "Requires fresh in-limit feedback and all arm controllers inactive";
      });
    ready_pub_ = node_->create_publisher<std_msgs::msg::Bool>(
      "/arm_real/hardware_ready", rclcpp::QoS(1).transient_local());
    subscription_ = node_->create_subscription<sensor_msgs::msg::JointState>(
      "/px100/joint_states", 1, [this](sensor_msgs::msg::JointState::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto stamp = rclcpp::Time(msg->header.stamp);
        const double age = (node_->now() - stamp).seconds();
        if (stamp.nanoseconds() <= feedback_stamp_ || age < -0.1 || age >= feedback_timeout_)
          return;
        if (msg->name.size() != msg->position.size()) return;
        std::array<double, 4> q;
        for (size_t i = 0; i < names_.size(); ++i) {
          if (std::count(msg->name.begin(), msg->name.end(), names_[i]) != 1) return;
          auto it = std::find(msg->name.begin(), msg->name.end(), names_[i]);
          if (it == msg->name.end()) return;
          const auto j = std::distance(msg->name.begin(), it);
          if (static_cast<size_t>(j) >= msg->position.size() || !std::isfinite(msg->position[j]))
            return;
          q[i] = msg->position[j];
        }
        feedback_stamp_ = stamp.nanoseconds();
        feedback_ = q; received_at_ = Clock::now(); received_ = true;
      });
    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_);
    thread_ = std::thread([this] { executor_->spin(); });
    const auto deadline = Clock::now() + std::chrono::seconds(10);
    while (Clock::now() < deadline) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (fresh()) {
          // Initialize once; no SDK command, torque change, or startup pose.
          positions_ = commands_ = feedback_;
          last_sent_ = feedback_;  // Do not publish a new target on controller startup.
          return Callback::SUCCESS;
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return Callback::ERROR;
  }
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override {
    std::vector<hardware_interface::StateInterface> out;
    for (size_t i = 0; i < names_.size(); ++i) out.emplace_back(names_[i], "position", &positions_[i]);
    return out;
  }
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override {
    std::vector<hardware_interface::CommandInterface> out;
    for (size_t i = 0; i < names_.size(); ++i) out.emplace_back(names_[i], "position", &commands_[i]);
    return out;
  }
  hardware_interface::return_type prepare_command_mode_switch(
    const std::vector<std::string> & start, const std::vector<std::string> & stop) override {
    std::lock_guard<std::mutex> lock(mutex_);
    auto next = active_;
    for (size_t i = 0; i < names_.size(); ++i) {
      const auto key = names_[i] + "/position";
      if (std::find(stop.begin(), stop.end(), key) != stop.end()) next[i] = false;
      if (std::find(start.begin(), start.end(), key) != start.end()) next[i] = true;
    }
    const auto count = std::count(next.begin(), next.end(), true);
    // Supported ownership modes: none, wrist only, full arm. No mixed writers.
    return (count == 0 || count == 4 || (count == 1 && next[3])) ?
      hardware_interface::return_type::OK : hardware_interface::return_type::ERROR;
  }
  hardware_interface::return_type perform_command_mode_switch(
    const std::vector<std::string> & start, const std::vector<std::string> & stop) override {
    std::lock_guard<std::mutex> lock(mutex_);
    for (size_t i = 0; i < names_.size(); ++i) {
      if (std::find(stop.begin(), stop.end(), names_[i] + "/position") != stop.end())
        active_[i] = false;
    }
    for (size_t i = 0; i < names_.size(); ++i) {
      if (std::find(start.begin(), start.end(), names_[i] + "/position") != start.end()) {
        // Direct mode may have moved the joint while the controller was inactive.
        // Seed the interface from the fresh state without emitting an SDK command.
        positions_[i] = commands_[i] = last_sent_[i] = feedback_[i];
        active_[i] = true;
      }
    }
    return hardware_interface::return_type::OK;
  }
  hardware_interface::return_type read(const rclcpp::Time &, const rclcpp::Duration &) override {
    std::lock_guard<std::mutex> lock(mutex_);
    if (fault_latched_) return hardware_interface::return_type::ERROR;
    if (!fresh()) return fault("SDK feedback expired; physical stop is unconfirmed");
    positions_ = feedback_; set_ready(true);
    return hardware_interface::return_type::OK;
  }
  hardware_interface::return_type write(const rclcpp::Time &, const rclcpp::Duration &) override {
    std::lock_guard<std::mutex> lock(mutex_);
    if (fault_latched_) return hardware_interface::return_type::ERROR;
    if (!fresh()) return fault("Cannot write without fresh SDK feedback");
    // controller_manager can call write() even with all controllers inactive.
    if (std::none_of(active_.begin(), active_.end(), [](bool v) { return v; }))
      return hardware_interface::return_type::OK;
    for (size_t i = 0; i < names_.size(); ++i)
      if (active_[i] && (!std::isfinite(commands_[i]) || commands_[i] < lower_[i] || commands_[i] > upper_[i]))
        return fault("Invalid/out-of-limit JTC command rejected");
    // Forward the controller's full-arm position command to the vendor SDK.
    if (std::all_of(active_.begin(), active_.end(), [](bool v) { return v; }) && commands_ != last_sent_) {
      interbotix_xs_msgs::msg::JointGroupCommand msg;
      msg.name = "arm"; msg.cmd.assign(commands_.begin(), commands_.end());
      command_pub_->publish(msg); last_sent_ = commands_;
    } else if (active_[3] && !active_[0] && commands_[3] != last_sent_[3]) {
      interbotix_xs_msgs::msg::JointSingleCommand msg;
      msg.name = names_[3]; msg.cmd = commands_[3];
      single_pub_->publish(msg); last_sent_[3] = commands_[3];
    }
    sensor_msgs::msg::JointState sent;
    sent.header.stamp = node_->now();
    for (size_t i = 0; i < names_.size(); ++i)
      if (std::isfinite(last_sent_[i])) {
        sent.name.push_back(names_[i]); sent.position.push_back(last_sent_[i]);
      }
    // Last published command, NOT a device acknowledgment or measured state.
    sent_pub_->publish(sent);
    return hardware_interface::return_type::OK;
  }
private:
  bool fresh() const {
    return received_ && std::chrono::duration<double>(Clock::now() - received_at_).count() < feedback_timeout_;
  }
  bool within(const std::array<double, 4> & q) const {
    for (size_t i = 0; i < names_.size(); ++i)
      if (!std::isfinite(q[i]) || q[i] < lower_[i] || q[i] > upper_[i]) return false;
    return true;
  }
  void set_ready(bool ready) {
    if (!ready_sent_ || ready != ready_) {
      std_msgs::msg::Bool msg; msg.data = ready;
      ready_pub_->publish(msg); ready_ = ready; ready_sent_ = true;
    }
  }
  hardware_interface::return_type fault(const char * message) {
    fault_latched_ = true;
    set_ready(false);
    RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000, "%s", message);
    return hardware_interface::return_type::ERROR;
  }
  const std::array<std::string, 4> names_{"waist", "shoulder", "elbow", "wrist_angle"};
  std::array<double, 4> lower_{}, upper_{}, positions_{}, commands_{}, feedback_{}, last_sent_{};
  std::mutex mutex_;
  bool received_{false}, ready_{false}, ready_sent_{false}, fault_latched_{false};
  std::array<bool, 4> active_{};
  double feedback_timeout_{0.5};
  int64_t feedback_stamp_{-1};
  Clock::time_point received_at_{};
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread thread_;
  rclcpp::Publisher<interbotix_xs_msgs::msg::JointGroupCommand>::SharedPtr command_pub_;
  rclcpp::Publisher<interbotix_xs_msgs::msg::JointSingleCommand>::SharedPtr single_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr sent_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr rebase_service_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr ready_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr subscription_;
};
}
PLUGINLIB_EXPORT_CLASS(tony_arm_control::InterbotixArmSystem, hardware_interface::SystemInterface)
