# Online SLAM navigation

## Topology-guided outer lap

Build/source the selected installation, then run:

```bash
ROS_DOMAIN_ID=94 ROS_LOCALHOST_ONLY=1 ros2 launch tony_slam topological_test.launch.py
```

The robot starts with a fresh SLAM map. In the left RViz Traffic Test panel,
click **开始拓扑绕圈** after startup. **取消任务** cancels its goal and stops
automatic mission progression; a manual navigation goal also interrupts the
mission. **复位整个测试** recreates the mission and scenario along with the
whole simulation. The right RViz continues to show native SLAM output.

`config/topological_route.yaml` contains only ordered outer-boundary corner
relations and the observed START. It contains no surveyed positions or course
lengths. A single `topological_mission` node consumes the evolving map/TF,
extracts local wall structure internally, and generates short observed-free
Nav2 goals. Recent `/scan_slam` returns supplement wall segments when a wall
is cropped or missing at an occupancy-grid edge; they never paint the map.
The task-specific Nav2 configuration prohibits unknown-space planning. Its
global costmap uses the live SLAM map; its local costmap uses current lidar
and inflation in odom, avoiding duplicate locally misaligned SLAM walls. No
Gazebo model, scene dimensions, fixture positions or truth pose is an input
to this robot node. Physical clearance/lookahead settings are in
`config/topological_control.yaml`.

The supported mission is the supplied course topology: an initially right-side
outer boundary, four ordered left turns, then return to the observed START.
The node stops on uncertain structure rather than treating unknown map edges
as walls. This is not a general building exploration or semantic room-recognition
system. The final start pose and original nearby occupied structure are both
checked; a failed/finished/canceled task requires full reset before another lap.

The independent test-only `course_event_scheduler` knows the actual simulation
geometry and reads `config/course_events.yaml`. STOP belongs to the edge after
corner 1, the red/green sphere to the edge after corner 3. Both initially are
absent. Each appears halfway from its actual preceding corner to its selected
physical placement. Camera-confirmed standstill starts a 5 s simulation-time
hold. STOP is removed; the red sphere becomes green for 1.5 s and disappears.
Existing perception alone releases the traffic locks. Scenario truth is never
fed to the robot's mission, SLAM, or traffic policy.

Headless/scaled checks use the same symbolic route:

```bash
ROS_DOMAIN_ID=95 ROS_LOCALHOST_ONLY=1 ros2 launch tony_slam topological_test.launch.py \
  gui:=false rviz:=false scenario_enabled:=false gazebo_master_uri:=http://127.0.0.1:11371
# In another sourced terminal with the same domain:
ROS_DOMAIN_ID=95 ROS_LOCALHOST_ONLY=1 python3 tests/topological_scenario_check.py --start
```

`scene_scale_x`/`scene_scale_y` change only the simulator and fixture geometry.
Use `scenario_enabled:=true` and add `--events` to validate traffic events.
`autostart_mission:=true` is available for unattended launches. Standalone robot
entry `topological_navigation.launch.py` has no fixture scheduler unless
`traffic_test:=true` is explicitly requested. ROS Trigger services are
`/mission/start` and `/mission/cancel`; state is `/mission/state`, test evidence
is `/scenario/state`, and learned node/goal markers are `/mission/markers`.

## Camera traffic test

After building and sourcing the selected installation, run:

```bash
ROS_DOMAIN_ID=94 ROS_LOCALHOST_ONLY=1 ros2 launch tony_slam traffic_test.launch.py
```

Gazebo shows the original course and robot. The left RViz window shows costmaps,
camera recognition and the **Traffic Test** panel; the right shows only the
native slam_toolbox `/map`.

- **复位整个测试**: restart the complete owned stack, restore the robot at
  START, discard the old SLAM graph, costmaps, pending goals and traffic locks,
  and restore test objects to their launch defaults (absent, red selected).
  Both RViz windows close and reopen; the button becomes available after
  fresh sensor/map data and an active Nav2 navigator are confirmed.
  This differs from the Navigation 2 panel's lifecycle-only **Reset**.
  Each run keeps its own log under `/tmp/tony_traffic_sessions/`.
  With `initial_stop:=true`, full reset restores that initial STOP as well.

- **Place STOP** / **Place Light**: click ground XY. Height stays 0.496 m so
  the objects intersect the lidar plane and appear in the camera. STOP faces
  the robot at placement time; select a point in the camera's forward view.
- **STOP 标志存在**: show/hide the physical sign. Recognizing it stops the
  robot; confirmed absence over 0.5 s of healthy images releases this lock.
- **红绿球存在** and the color selector control the separate physical ball.
  Recognizing red latches a stop. Hiding red does not release it; stable green
  for 0.3 s does. Green does not release a concurrent STOP lock.
- **Publish Point** / **Nav2 Goal** set a destination. The supervisor preserves
  it across traffic waits and replans after release. A newer goal replaces the
  old one; cancelling a goal prevents its later resumption.
  For several points, use the Navigation 2 panel's **Nav Through Poses** mode;
  both standard navigation actions pass through the same supervisor.

Recognition uses actual RGB pixels with OpenCV, not fixture state. RGB-D/TF
association masks only corresponding lidar returns from `/scan_slam`.
slam_toolbox consumes that filtered topic; Nav2 obstacle layers retain raw
`/scan`. The final velocity gate is the sole `/cmd_vel` publisher and fails to
zero on stale perception, supervisor heartbeat or navigation commands.
Configuration: `config/traffic.yaml`. Four functional nodes live in
`tony_slam_traffic/`; the fifth scene controller and RViz/Gazebo UI plugins are
test fixtures enabled only by `traffic_test.launch.py`.

The scope is front-facing STOP artwork and solid red/green spheres. Unrelated
rectangular boxes remain normal map obstacles. Occlusion and out-of-view
objects are not equivalent to physical removal; keep test props visible in
the camera as specified by the task.

Run logic/vision checks with `python3 -m unittest discover -s tests -v`.
For the real-sensor regression, first start a **fresh** test instance with
`gui:=false rviz:=false initial_stop:=true`, then in another sourced terminal
of the same ROS domain run `python3 tests/traffic_scenario_check.py`.
It checks first-map filtering, both traffic locks, physical standstill,
navigation resumption and velocity-topic ownership. Results/screenshots go
to `/tmp/tony_traffic_checks/`, outside Git. The test moves the simulated robot.

The full reset service is also available without RViz:
`ros2 service call /traffic/test/reset std_srvs/srv/Trigger '{}'`.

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
The scene launcher also derives an `IGN_PARTITION` from each master URI for
both gzserver and gzclient. Gazebo 11's initial `/scene_info` rendering service
uses Ignition transport, so distinct legacy master ports alone do not isolate
scene geometry. A manually started client must use the same partition printed
by the scene launch, or preferably be started through that launch.
Native GUI launches also clear inherited IDE desktop-launch identifiers and
Snap module hints. This keeps RViz/Gazebo independent of the parent VS Code
application group and avoids mislabelled unresponsive-window dialogs.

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
`urdf/robot.urdf` is the single robot description: visuals, reviewed collision
geometry, inertia and joints live together. Gazebo and the navigation footprint
read its collision tags directly. `robot.srdf` remains the separate planning
semantics and collision-pair policy; it does not define geometry.
`rviz_collision_compare.launch.py` derives its collision-only comparison model
in memory from the same URDF; no second collision URDF needs synchronization.
The comparison uses suffixed TF names only for the temporary display copy.
The chassis and wheel collisions retain their accepted dimensions and transforms.
The fixed support has a lower cylindrical envelope and an upper box with its
front face toward the arm (+X). The upper box follows the support/pan-tilt body;
camera, lidar and the thin roof lip do not push that main front face forward.
The roof lip is a separate thin box, and camera/lidar retain separate box/cylinder
collisions. The fixed pan/tilt pieces are included in the support envelope. Main arm
links use individual convex hulls, with two wrist-housing pieces, three drive-bar
pieces and six pieces per finger to retain the gripping surfaces and opening.
The robot has 32 collision shapes instead of the former 884.
`scripts/simplify_robot_collisions.py` is an offline authoring tool using SciPy
ConvexHull and preserved source meshes. It updates this same canonical URDF and
its provenance manifests; it is never run automatically by Gazebo or the build.
The source meshes remain for reproducibility; runtime uses only the selected
primitive and simplified-mesh collision tags. Future movable pan/tilt or arm
navigation requires revisiting the fixed envelope or joint-dependent footprint.
Geometry assets and their provenance remain in `urdf/`,
`meshes/` and `model_manifest.json`.

## Local records

`Docs/context/`, `course/`, build products, runtime logs and recordings are
local archives excluded by `.gitignore` and by explicit package install lists.
They are not runtime inputs. Repository history preserves earlier resources.

## Continuous topology tracking and observation

The topology mission selects `config/topological_navigation.xml` for one public
NavigateToPose action. The installed Nav2 GoalUpdater consumes `/goal_update`
and replans at 2 Hz while FollowPath/RPP continues tracking. The task evaluates
observations at 4 Hz and moves its horizon after 0.12 m of target change.
This avoids terminal braking at every intermediate straight-line target.
Corner heading transitions, traffic holds and the final START pose still
require appropriate slowing or stopping. Ordinary clicked goals retain the
stock terminal behavior tree.

`config/topological_control.yaml` sets the task horizon (0.45–0.95 m), bounded
by measured forward obstacle distance. This is separate from RPP's existing
velocity-scaled carrot and obstacle-based speed regulation. No controller is
reimplemented. A traffic resume uses the latest rolling target rather than the
original action's now-obsolete pose.

The small BehaviorTree.CPP `TopologyGuard` plugin bridges fresh mission
permissions into Nav2's existing planner, controller, Spin, Wait and BackUp
nodes. Geometry uncertainty first halts navigation, then after 1.5 s permits
a checked 0.35 rad observation and return. Continued uncertainty can permit
0.10 m of backup at 0.04 m/s. At most two observation cycles and a 35 s
uncertainty deadline are allowed. Rear unknown space or a blocked swept
footprint prevents backup. Traffic holds suspend recovery; cancellation
halts the entire tree. Missing mission heartbeat expires after 0.8 s and cancels
the active motion, followed by native acceleration-limited braking.

The topology launch projects all reviewed collision meshes through the same
zero-joint transforms frozen by the simulator and computes a conservative
convex XY footprint, including the extended arm and bumper. Both Nav2
costmaps use this polygon; RPP and recovery behaviors consume it for collision
checks. Task recovery permissions also check filled polygon sweeps against
known-free map cells and fresh raw laser hits. RViz shows the resulting outline.
The current projection reaches x=0.3292 m forward of base_link. If arm motion
is introduced, replace the frozen projection with joint-state-driven updates
before moving those joints during navigation.

Gazebo's encoder plugin reports the magnitude of forward speed even during
reverse travel. `signed_wheel_odometry` preserves its pose, stamps and
covariances and restores the speed sign from consecutive encoder displacement
projected onto the encoder heading. The plugin publishes `/wheel/odometry_raw`;
EKF still consumes `/wheel/odometry`. No simulator truth or commanded velocity
is used to infer motion. This is required for closed-loop smoothing and backup.
