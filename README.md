# tony_slam robot description

This ROS 2 package contains the project’s whole-robot description for SLAM, TF visualization, and collision-aware planning. It includes the Create3 mobile base, PX100 arm/gripper, pan-tilt assembly, camera, lidar, and their original visual/collision meshes. The URDF has 58 links, 57 joints, and 925 collision geometries. `urdf/robot.srdf` contains the existing MoveIt group and allowed-contact configuration.

The source geometry and joint model were exported from `robot124/collision_model/whole_robot_gazebo.urdf`, the project collision policy, and the adaptive model’s `kinematics.json`. Gazebo and `ros2_control` plugin blocks are omitted from this planning/description URDF. Mesh references use `package://tony_slam/meshes/...` so the package can be relocated. Source and packaged hashes are recorded in `model_manifest.json` and `urdf/description_manifest.json`.

Build from a ROS 2 workspace with `colcon build --packages-select tony_slam`; source that workspace’s `install/setup.bash` before using `package://tony_slam/...` references. The URDF describes model geometry and joint topology; it does not include IP-specific robot hardware settings or course objects.

The `course/` directory also contains the current task specification, the extracted course topology configuration, and the Nav2 map/costmap configuration snapshot. See `course/README.md` for the distinction between task order, observed SLAM map, and the route keepout mask.

## Gazebo course scene (initial reconstruction)

`gazebo/course_world.sdf` contains a proportional first-pass reconstruction of the supplied course diagram, excluding the traffic light, STOP sign, PICK/PLACE task props, and boxes. The perimeter and black Park U-walls are static collision geometry. The pink Park floor is empty; only the left gray block is solid there. Other gray obstacles are static collision geometry. `config/course_scene.yaml` records the estimated dimensions and the initial robot pose. The clear corridor at START, between the north boundary inner face and the Park north wall outer face, is 0.710 m, twice the measured base-plus-bumper diameter (0.355 m); the full course is scaled from that pixel gap. The initial pose is centered in that corridor and faces left (yaw=pi), matching the map arrow. Wall/obstacle height is 0.662 m, about 0.1507 m above the lidar housing top at the current START placement. These are image-derived estimates, not surveyed dimensions.

The `gazebo_course.launch.py` launch file merges the original robot visuals with the reviewed collisions from `urdf/robot_collision.urdf`, converts a static zero-joint runtime copy using Gazebo, and embeds it in the course at START before loading. It preserves 21 visual elements and 884 collision shapes. The base pose is (-1.901803, 3.055563, 0.0178) m with yaw=pi; the caster rests on the floor. Native gzserver/gzclient use loopback transport, and the robot collision overlay opens automatically (`show_collisions:=false` disables this). This is a fixed initial-pose presentation without drive, arm, sensor, or ros2_control simulation plugins. Runtime model preparation preserves the repository joint definitions.

After installing Gazebo Classic 11 and `ros-humble-gazebo-ros-pkgs`, build and source the package in a ROS 2 workspace, then run:

```bash
ros2 launch tony_slam gazebo_course.launch.py
```


## Collision model comparison in RViz

`urdf/robot_collision.urdf` is generated from `urdf/robot.urdf` by `scripts/generate_collision_urdf.py` and contains no visual geometry. Arm, gripper, pan-tilt and camera links retain their source collision meshes. The base uses one cylinder (radius 0.16741978 m, thickness 0.082835016835 m, center z=0.0532825165825 m); its raised underside matches the original wheel-centerline side exposure. Drive wheels retain their original cylinders, and the caster remains a sphere. `launch/rviz_collision_compare.launch.py` opens original visuals on the left and colored collision geometry on the right in the same zero-joint pose. These reviewed collision shapes are also used by the Gazebo presentation.

Build and launch with:

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select tony_slam
source install/setup.bash
ros2 launch tony_slam rviz_collision_compare.launch.py
```

The scene scale uses the measured base-plus-bumper diameter (about 0.355 m) as the footprint reference, so the START corridor clear width is about 0.710 m.
