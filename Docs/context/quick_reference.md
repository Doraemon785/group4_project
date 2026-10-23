# Quick Reference

After Gazebo Classic 11, `ros-humble-gazebo-ros-pkgs`, and colcon are installed:

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select tony_slam
source install/setup.bash
ros2 launch tony_slam gazebo_course.launch.py
```

Launch arguments `robot_x`, `robot_y`, `robot_z`, `robot_yaw`, and `world` override defaults. `gui:=false` runs headless; `show_collisions:=false` suppresses the automatic robot collision overlay. The robot is a fixed initial-pose presentation containing original visuals and the reviewed collision shapes.

Default base pose: (-1.901803, 3.055563, 0.0178) m, yaw=pi. Scene estimates are kept in `config/course_scene.yaml` and mirrored into the SDF. Launch logs print the temporary combined world path under `/tmp/tony_slam_gazebo_*/`.

Query the running Gazebo pose without ROS simulation services:

```bash
GAZEBO_IP=127.0.0.1 GAZEBO_MASTER_URI=http://127.0.0.1:11345 gz model -w tony_course -m tony_slam_robot -p
```
