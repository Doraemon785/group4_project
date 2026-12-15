# 真机课程构建输入

- `interbotix_xs_msgs/` 来自 [Interbotix ROS Core](https://github.com/Interbotix/interbotix_ros_core/tree/af18d4fe24ba08e09a0f1e92afaca1863e3205de/interbotix_ros_xseries/interbotix_xs_msgs)，保留 BSD 许可。
- `pan_tilt_msgs/` 为课程机器人厂商工作区的 1.0.0 接口包，许可按 package.xml 为 MIT。以上两个包在工作站由 colcon 构建，机器人继续使用与驱动匹配的厂商接口。
- [Nav2 Smac Planner Humble 1.1.20-1](https://github.com/ros2-gbp/navigation2-release/tree/release/humble/nav2_smac_planner/1.1.20-1) 的源码归档由 `cmake/strict_smac/CMakeLists.txt` 校验并在构建目录应用课程补丁。
- [geometry2 0.25.20](https://github.com/ros2/geometry2/tree/0.25.20) 的源码归档由 `scripts/prepare_course_tf2.sh` 校验，仅在需要兼容处理的 Humble 版本编译 tf2 和 tf2_ros。

系统软件包清单及安装逻辑见 [install_dependencies.sh](../hardware/tony_course_robot/install_dependencies.sh)。驱动、设备和首次部署要求见 [机器人接口](../hardware/tony_course_robot/README.md)。
