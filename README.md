# tony_slam robot description

This ROS 2 package contains the project’s whole-robot description for SLAM, TF visualization, and collision-aware planning. It includes the Create3 mobile base, PX100 arm/gripper, pan-tilt assembly, camera, lidar, and their original visual/collision meshes. The URDF has 58 links, 57 joints, and 925 collision geometries. `urdf/robot.srdf` contains the existing MoveIt group and allowed-contact configuration.

The source geometry and joint model were exported from `robot124/collision_model/whole_robot_gazebo.urdf`, the project collision policy, and the adaptive model’s `kinematics.json`. Gazebo and `ros2_control` plugin blocks are omitted from this planning/description URDF. Mesh references use `package://tony_slam/meshes/...` so the package can be relocated. Source and packaged hashes are recorded in `model_manifest.json` and `urdf/description_manifest.json`.

Build from a ROS 2 workspace with `colcon build --packages-select tony_slam`; source that workspace’s `install/setup.bash` before using `package://tony_slam/...` references. The URDF describes model geometry and joint topology; it does not include IP-specific robot hardware settings or course objects.

The `course/` directory also contains the current task specification, the extracted course topology configuration, and the Nav2 map/costmap configuration snapshot. See `course/README.md` for the distinction between task order, observed SLAM map, and the route keepout mask.
