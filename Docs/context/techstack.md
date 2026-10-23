# Tech Stack and Paths

- ROS 2 Humble on Ubuntu 22.04.
- ROS package build type: `ament_cmake`; intended workspace build: `colcon build --packages-select tony_slam`.
- Intended simulator: Gazebo Classic 11 with `gazebo_ros` (`ros-humble-gazebo-ros-pkgs`).
- Scene entry point: `ros2 launch tony_slam gazebo_course.launch.py` after building and sourcing the workspace.
- Installed and confirmed: Gazebo Classic 11.10.2, ROS Humble `gazebo_ros`, and colcon. Package build and scene launch have succeeded.

- RViz collision overlay: `ros2 launch tony_slam rviz_collision_compare.launch.py`.
- Course presentation uses native Gazebo processes launched by ROS launch, with loopback Gazebo transport on 127.0.0.1:11345. ROS Gazebo system plugins stalled during initialization on this machine and are not loaded by the presentation entry point. No ROS simulation services/sensor streams are provided in this mode.
