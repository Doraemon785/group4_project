// Mock UI/ownership adapter. All motion calculations use upstream PoseTracking/Servo.
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <thread>
#include <controller_manager_msgs/srv/list_hardware_components.hpp>
#include <controller_manager_msgs/srv/switch_controller.hpp>
#include <moveit/planning_scene_monitor/planning_scene_monitor.h>
#include <moveit_servo/pose_tracking.h>
#include <moveit_servo/servo_parameters.h>
#include <moveit_servo/status_codes.h>
#include <moveit_msgs/srv/change_drift_dimensions.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/int8.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <visualization_msgs/msg/interactive_marker_feedback.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <yaml-cpp/yaml.h>

using namespace std::chrono_literals;
using Feedback = visualization_msgs::msg::InteractiveMarkerFeedback;
using Switch = controller_manager_msgs::srv::SwitchController;
using Hardware = controller_manager_msgs::srv::ListHardwareComponents;
using Drift = moveit_msgs::srv::ChangeDriftDimensions;

class ArmServoBridge
{
public:
  explicit ArmServoBridge(const rclcpp::Node::SharedPtr& node) : node_(node)
  {
    auto parameters = moveit_servo::ServoParameters::makeServoParameters(node_);
    if (!parameters) throw std::runtime_error("Invalid Servo parameters");
    scene_ = std::make_shared<planning_scene_monitor::PlanningSceneMonitor>(node_, "robot_description");
    scene_->startStateMonitor(parameters->joint_topic);
    scene_->startSceneMonitor(parameters->monitored_planning_scene_topic);
    scene_->getStateMonitor()->enableCopyDynamics(true);
    tracking_ = std::make_unique<moveit_servo::PoseTracking>(node_, parameters, scene_);
    tracking_->servo_->setPaused(true);
    control_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    clients_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    switch_ = node_->create_client<Switch>("/px100/controller_manager/switch_controller",
      rmw_qos_profile_services_default, clients_group_);
    hardware_ = node_->create_client<Hardware>("/px100/controller_manager/list_hardware_components",
      rmw_qos_profile_services_default, clients_group_);
    drift_ = node_->create_client<Drift>("/arm_servo/change_drift_dimensions",
      rmw_qos_profile_services_default, clients_group_);
    auto qos = rclcpp::QoS(1).transient_local();
    enabled_pub_ = node_->create_publisher<std_msgs::msg::Bool>("~/enabled", qos);
    status_pub_ = node_->create_publisher<std_msgs::msg::String>("~/message", qos);
    names_pub_ = node_->create_publisher<std_msgs::msg::String>("~/saved_poses", qos);
    target_pub_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>("target_pose", 1);
    enabled_service_ = node_->create_service<std_srvs::srv::SetBool>("~/set_enabled",
      [this](const std_srvs::srv::SetBool::Request::SharedPtr req,
             std_srvs::srv::SetBool::Response::SharedPtr res) {
        try { setEnabled(req->data); res->success = true; res->message = enabled_ ? "Servo enabled" : "Servo disabled"; }
        catch (const std::exception& e) { res->success = false; res->message = e.what(); publishEnabled(); message(e.what()); }
      }, rmw_qos_profile_services_default, control_group_);
    rclcpp::SubscriptionOptions options;
    options.callback_group=control_group_;
    servo_status_sub_ = node_->create_subscription<std_msgs::msg::Int8>("~/servo_status",10,
      [this](std_msgs::msg::Int8::ConstSharedPtr msg) {
        if (enabled_ && msg->data != previous_status_)
        {
          const auto code=static_cast<moveit_servo::StatusCode>(msg->data);
          const auto found=moveit_servo::SERVO_STATUS_CODE_MAP.find(code);
          if (found!=moveit_servo::SERVO_STATUS_CODE_MAP.end()) message("Servo: "+found->second);
        }
        previous_status_=msg->data;
      },options);
    heartbeat_sub_ = node_->create_subscription<std_msgs::msg::Empty>("~/heartbeat", 1,
      [this](std_msgs::msg::Empty::ConstSharedPtr) { heartbeat_ = node_->now(); },options);
    feedback_sub_ = node_->create_subscription<Feedback>(
      "/rviz_moveit_motion_planning_display/robot_interaction_interactive_marker_topic/feedback", 10,
      [this](Feedback::ConstSharedPtr msg) { feedback(*msg); },options);
    save_sub_ = node_->create_subscription<std_msgs::msg::String>("~/save_pose", 10,
      [this](std_msgs::msg::String::ConstSharedPtr msg) {
        try { save(msg->data); } catch (const std::exception& e) { message(e.what()); }
      },options);
    timer_ = node_->create_wall_timer(20ms, [this] { tick(); },control_group_);
    worker_ = std::thread([this] {
      while (!quit_)
      {
        if (enabled_ && dragging_)
        {
          working_ = true;
          try
          {
            if (enabled_ && dragging_)
              tracking_->moveToPose(Eigen::Vector3d::Constant(0.002), 3.2, 0.3);
          }
          catch(const std::exception& e)
          {
            dragging_=false;
            if (rclcpp::ok()) message(std::string("PoseTracking stopped: ")+e.what());
          }
          working_ = false;
        }
        std::this_thread::sleep_for(20ms);
      }
    });
    publishEnabled();
    message("Servo OFF. Use Plan/Execute to reach ready before enabling.");
    try { publishNames(); } catch(const std::exception& e) { message(e.what()); }
  }

  ~ArmServoBridge()
  {
    enabled_ = false; dragging_ = false; quit_ = true;
    try { tracking_->stopMotion(); } catch(const std::exception&) {}
    if (worker_.joinable()) worker_.join();
    tracking_->servo_->setPaused(true);
  }

private:
  template<class S>
  typename S::Response::SharedPtr call(typename rclcpp::Client<S>::SharedPtr client,
                                     typename S::Request::SharedPtr request)
  {
    if (!client->wait_for_service(2s)) throw std::runtime_error("Required service is unavailable");
    auto future = client->async_send_request(request);
    if (future.wait_for(3s) != std::future_status::ready)
      throw std::runtime_error(std::string("Service timed out: ")+client->get_service_name());
    return future.get();
  }

  void setEnabled(bool value)
  {
    if (value == enabled_ && value == servo_owned_) return;
    if (value)
    {
      if ((node_->now()-heartbeat_).seconds() > 0.8) throw std::runtime_error("RViz heartbeat missing");
      auto hw = call<Hardware>(hardware_, std::make_shared<Hardware::Request>());
      if (hw->component.size() != 1 || hw->component.front().class_type != "mock_components/GenericSystem")
        throw std::runtime_error("Servo demo requires GenericSystem Mock hardware");
      if ((node_->now()-scene_->getStateMonitor()->getCurrentStateTime()).seconds() > 0.5)
        throw std::runtime_error("Joint feedback is stale");
      auto drift = std::make_shared<Drift::Request>();
      drift->drift_x_rotation = drift->drift_y_rotation = drift->drift_z_rotation = true;
      if (!call<Drift>(drift_, drift)->success) throw std::runtime_error("Cannot configure XYZ-only Servo");
    }
    dragging_ = false;
    if (!value)
    {
      enabled_ = false;
      tracking_->stopMotion();
      for (int i=0; working_ && i<50; ++i) std::this_thread::sleep_for(20ms);
      if (working_) throw std::runtime_error("Servo worker has not stopped");
      // Allow official Servo halt messages to reach JTC before changing ownership.
      std::this_thread::sleep_for(200ms);
      tracking_->servo_->setPaused(true);
    }
    auto req = std::make_shared<Switch::Request>();
    req->activate_controllers = {value ? "servo_controller" : "arm_controller"};
    req->deactivate_controllers = {value ? "arm_controller" : "servo_controller"};
    req->strictness = Switch::Request::STRICT;
    req->timeout.sec = 2;
    if (!call<Switch>(switch_, req)->ok) throw std::runtime_error("Controller switch failed");
    servo_owned_=value;
    tracking_->resetTargetPose();
    enabled_ = value;
    if (value) tracking_->servo_->setPaused(false);
    publishEnabled();
    message(value ? "Servo ON: drag the native goal sphere; release to stop. Plan/Execute is inactive."
                  : "Servo OFF: Plan/Execute restored.");
  }

  void feedback(const Feedback& msg)
  {
    if (!enabled_ || msg.marker_name != "EE:goal_px100/ee_gripper_link") return;
    if (msg.event_type == Feedback::MOUSE_UP)
    {
      dragging_ = false; tracking_->stopMotion(); return;
    }
    if (msg.event_type == Feedback::MOUSE_DOWN || msg.event_type == Feedback::POSE_UPDATE)
    {
      geometry_msgs::msg::TransformStamped actual;
      if (!tracking_->getCommandFrameTransform(actual)) return;
      // Transform native RViz fixed-frame feedback into the model frame. Bound the input
      // target distance, rather than replacing upstream Servo's speed controller.
      geometry_msgs::msg::PoseStamped requested;
      requested.header=msg.header; requested.pose=msg.pose;
      if (requested.header.frame_id != "base_link")
      {
        requested.header.stamp=rclcpp::Time(0);
        try { requested=scene_->getTFClient()->transform(requested,"base_link",tf2::durationFromSec(0.05)); }
        catch(const tf2::TransformException&) { dragging_=false;tracking_->stopMotion();return; }
      }
      const auto& p=requested.pose.position; const auto& a=actual.transform.translation;
      double distance=std::hypot(std::hypot(p.x-a.x,p.y-a.y),p.z-a.z);
      if (!std::isfinite(distance) || distance > 0.05)
      { dragging_=false; tracking_->stopMotion(); message("Drag target exceeds 5 cm; release and drag closer."); return; }
      target_=requested; dragging_=true;
    }
    if (dragging_) feedback_time_=node_->now();
  }

  void tick()
  {
    if (!enabled_) return;
    if ((node_->now()-heartbeat_).seconds() > 0.8 ||
        (node_->now()-scene_->getStateMonitor()->getCurrentStateTime()).seconds() > 0.5)
    {
      try { setEnabled(false); message("Servo stopped: GUI or feedback watchdog."); }
      catch (const std::exception& e) { tracking_->servo_->setPaused(true); publishEnabled(); message(e.what()); }
      return;
    }
    if (dragging_ && (node_->now()-feedback_time_).seconds() > 0.6)
    { dragging_=false; tracking_->stopMotion(); }
    if (dragging_)
    { target_.header.stamp=node_->now(); target_pub_->publish(target_); }
  }

  void save(std::string name)
  {
    if ((node_->now()-scene_->getStateMonitor()->getCurrentStateTime()).seconds() > 0.5)
      throw std::runtime_error("Cannot save stale joint feedback");
    if (name.empty()) name="pose_"+std::to_string(node_->now().nanoseconds());
    if (name.size()>64 || name.find_first_of("/\\\n\r")!=std::string::npos)
      throw std::runtime_error("Pose name must be <=64 characters without slash or newline");
    const auto state=scene_->getStateMonitor()->getCurrentState();
    const auto tf=state->getGlobalLinkTransform("px100/ee_gripper_link");
    const Eigen::Quaterniond q(tf.rotation());
    const std::filesystem::path path(node_->get_parameter("saved_poses_file").as_string());
    YAML::Node data=std::filesystem::exists(path) ? YAML::LoadFile(path.string()) : YAML::Node();
    data["poses"][name]=YAML::Node();
    auto entry=data["poses"][name];
    entry["frame_id"]="base_link";
    entry["source"]="Mock joint feedback";
    entry["stamp_ns"]=node_->now().nanoseconds();
    for (const auto& joint : {"waist","shoulder","elbow","wrist_angle","left_finger","right_finger"})
      entry["joints"][joint]=state->getVariablePosition(joint);
    for (int i=0;i<3;++i) entry["position"].push_back(tf.translation()[i]);
    for (double v : {q.x(),q.y(),q.z(),q.w()}) entry["orientation_xyzw"].push_back(v);
    std::filesystem::create_directories(path.parent_path());
    const auto temp=path.string()+".tmp";
    { std::ofstream output(temp); output << data; output.flush(); if (!output) throw std::runtime_error("Pose write failed"); }
    std::filesystem::rename(temp,path);
    publishNames(); message("Saved actual pose: "+name+" → "+path.string());
  }

  void publishEnabled()
  { std_msgs::msg::Bool m; m.data=enabled_; enabled_pub_->publish(m); }
  void message(const std::string& text)
  { std_msgs::msg::String m; m.data=text; status_pub_->publish(m); }
  void publishNames()
  {
    std_msgs::msg::String msg;
    const auto path=node_->get_parameter("saved_poses_file").as_string();
    if (std::filesystem::exists(path))
      for (const auto& pair : YAML::LoadFile(path)["poses"]) msg.data+=pair.first.as<std::string>()+"\n";
    names_pub_->publish(msg);
  }

  rclcpp::Node::SharedPtr node_;
  planning_scene_monitor::PlanningSceneMonitorPtr scene_;
  std::unique_ptr<moveit_servo::PoseTracking> tracking_;
  rclcpp::CallbackGroup::SharedPtr clients_group_,control_group_;
  rclcpp::Client<Switch>::SharedPtr switch_;
  rclcpp::Client<Hardware>::SharedPtr hardware_;
  rclcpp::Client<Drift>::SharedPtr drift_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr enabled_service_;
  rclcpp::Subscription<Feedback>::SharedPtr feedback_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr heartbeat_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr save_sub_;
  rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr servo_status_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr enabled_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_,names_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr target_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  geometry_msgs::msg::PoseStamped target_;
  rclcpp::Time heartbeat_{0,0,RCL_ROS_TIME},feedback_time_{0,0,RCL_ROS_TIME};
  std::atomic<bool> enabled_{false},dragging_{false},working_{false},quit_{false};
  bool servo_owned_=false;
  int previous_status_=0;
  std::thread worker_;
};

int main(int argc,char** argv)
{
  rclcpp::init(argc,argv);
  auto node=std::make_shared<rclcpp::Node>("arm_servo");
  // Servo and PoseTracking declare their own parameter namespace.
  for (const auto& [name,value] : node->get_node_parameters_interface()->get_parameter_overrides())
    if (name.rfind("moveit_servo.",0)!=0 && !node->has_parameter(name)) node->declare_parameter(name,value);
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(),4);
  executor.add_node(node);
  {
    ArmServoBridge bridge(node);
    executor.spin();
  }
  rclcpp::shutdown();
}
