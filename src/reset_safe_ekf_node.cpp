// robot_localization 3.5.4 declares reset_on_time_jump but does not act on it.
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <robot_localization/ros_filter_types.hpp>
#include <rosgraph_msgs/msg/clock.hpp>

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.arguments({"ekf_filter_node"});
  auto filter = std::make_shared<robot_localization::RosEkf>(options);
  filter->initialize();
  bool seen_clock = false;
  int64_t last_time = 0;
  // This subscription shares the single-thread executor with filter callbacks,
  // so reset() cannot race a measurement update. EKF math remains in rl_lib.
  auto clock_subscription = filter->create_subscription<rosgraph_msgs::msg::Clock>(
    "/clock", rclcpp::ClockQoS(),
    [&](rosgraph_msgs::msg::Clock::ConstSharedPtr msg) {
      const int64_t now = rclcpp::Time(msg->clock).nanoseconds();
      if (seen_clock && now < last_time &&
        filter->get_parameter("use_sim_time").as_bool() &&
        filter->get_parameter("reset_on_time_jump").as_bool())
      {
        filter->reset();
        RCLCPP_WARN(filter->get_logger(),
          "Simulation time moved backwards; reset upstream EKF measurement history");
      }
      seen_clock = true;
      last_time = now;
    });
  rclcpp::spin(filter);
  rclcpp::shutdown();
  return 0;
}
