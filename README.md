# Online SLAM navigation

ROS 2 Humble / Gazebo Classic 11 robot simulation and Navigation2.
The robot model, reviewed collision geometry, course scene, encoder odometry,
IMU and reset-safe robot_localization EKF are packaged with this version.

## Build and run

Use a fresh terminal for the selected checkout. Each commit has its own build
and install directories, preventing old executables from another checkout from
being reused. Run from the repository root:

```bash
source /opt/ros/humble/setup.bash
bash scripts/build_workspace.sh
source install/$(git rev-parse --short=12 HEAD)/setup.bash
ROS_DOMAIN_ID=90 ROS_LOCALHOST_ONLY=1 ros2 launch tony_slam slam_navigation.launch.py
```

`gui:=false rviz:=false` runs without the two graphical clients.
Use a separate ROS domain and Gazebo master port for concurrent simulations.

## Navigation

slam_toolbox builds `/map` from `/scan` and publishes `map -> odom`.
The EKF publishes `odom -> base_link`. Configuration lives in
`config/slam_toolbox.yaml`, `config/nav2_slam.yaml` and `config/ekf.yaml`.
In RViz, **Publish Point** selects a navigation destination; **Nav2 Goal** also
sets its final heading. RViz shows the live map, both costmaps, laser and paths.
Unobserved space may be planned through; immediate motion remains constrained
by measured obstacles and the robot envelope.

The default Gazebo master is `http://127.0.0.1:11349`.

## Scene and collision inspection

`gazebo/course_world.sdf` and `config/course_scene.yaml` describe the course.
The START corridor is 0.710 m wide; image-derived wall height is 0.662 m.
The robot starts near (-1.901803, 3.055563), facing west.
`rviz_collision_compare.launch.py` compares original visuals with reviewed
collision geometry. Geometry assets and their provenance remain in `urdf/`,
`meshes/` and `model_manifest.json`.

## Local records

`Docs/context/`, `course/`, build products, runtime logs and recordings are
local archives excluded by `.gitignore` and by explicit package install lists.
They are not runtime inputs. Repository history preserves earlier resources.
