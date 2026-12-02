# Mobile manipulation course

## Physical course on the surveyed field

The physical course uses Nav2 Map Server and AMCL on the saved occupancy grid. After starting the robot interfaces, open the course windows on the workstation:

```bash
ros2 launch tony_slam full_course.launch.py real:=true domain_id:=129 enable_motion:=false
```

With the robot inside the surveyed field, initialize AMCL from another sourced terminal:

```bash
bash scripts/localize_real_field.sh 129
```

AMCL distributes particles over the map’s free cells and possible headings, then scores them against the lidar observations. Check in RViz that particles cluster at the robot’s actual location, its heading is correct, and scan returns align with the walls. This procedure requires no starting coordinates or heading from the operator. RViz **2D Pose Estimate** is an optional way to seed the filter when the approximate pose is known.

For a physical run, use `enable_motion:=true` and click **开始完整课程** after localization. The mission sends the surveyed northwest, southwest and southeast corner goals in the map frame. Station docking uses live camera observations. The return goal includes the position and heading measured when this run began. The operator does not need to type corner coordinates. [Physical course instructions](Docs/full_course/README.md#真机调试) · [Surveyed corner goals](maps/real_field_landmarks.yaml)

The global static layer uses the saved grid throughout the run. Inflation, robot clearance and station keepouts are applied on top of it. Live lidar marks and clears temporary obstacles in the rolling local costmap. The default full-course Gazebo simulation also uses this map and AMCL. The original online-mapping course is available with `use_surveyed_field:=false`. [Field map](maps/real_field.yaml)

## Gazebo: fixed-base pick and hold

完整的中文配置、启动/复位说明、控制接口和验收标准见
[Gazebo 机械臂夹取仿真 README](Docs/gazebo_pick/README.md)。该文档随源码版本保存。

Build and source the workspace, then run:

```bash
ros2 launch tony_slam gazebo_pick_demo.launch.py
```

This creates only the fixed robot, a static 150 × 200 × 220 mm support box,
a free 30 mm / 10 g cube, and the ground/light. The chassis is locked to the
world; only the arm and two fingers move. It uses local ROS domain 203 and
Gazebo master `http://127.0.0.1:11385`, separately from navigation and Mock.
Gazebo 11 and `ros-humble-gazebo-ros2-control` are required.

The task automatically opens, approaches, closes with bounded finger effort,
then lifts and holds. Joint recipes and dimensions are in `config/pick_demo.yaml`.
MoveIt plans the arm; GazeboSystem position PID applies arm torques, and two
standard effort GripperActionControllers drive the physical fingers. Cube mass,
gravity, contacts and friction remain active. The attached cube in MoveIt's
planning scene is collision bookkeeping only; no Gazebo weld/attachment plugin
or object pose-setting service carries the cube.

`gui:=false` runs without the window. `auto_pick:=false` waits for
`/pick_demo/start` (`std_srvs/srv/Trigger`) before starting. Restart this isolated
launch to restore the initial physical scene; the start service is single-run.
Results are written to `/tmp/tony_pick_result.json` (`report_file:=...` overrides
it), and `/pick_demo/status` reports the stage. A successful result requires
physical contact on both fingers, cube lift above 35 mm, five simulated seconds
of sustained hold, and a stationary fixed base. The final grip remains active.

## Arm Mock: MoveIt 2 and ros2_control

Build in this workspace on `main`, then source the installation printed by the
build script. Stop a running arm demo before rebuilding its installation.

```bash
bash scripts/build_workspace.sh
source install/$(git rev-parse --short=12 HEAD)/setup.bash
ros2 launch tony_slam arm_moveit_demo.launch.py
```

This opens RViz with the complete robot and MotionPlanning panel. It runs on
local-only ROS domain 201 independently of navigation or a real robot. All hardware
is `mock_components/GenericSystem`; there is no serial driver, Gazebo or base
velocity source. Startup sends no trajectory. `rviz:=false` starts the same Mock
control/planning stack without the GUI; `domain_id:=202` is used by the fixture.
Hardware robot domain 29 is rejected. The domain setting applies to the spawned
nodes; use the matching `ROS_DOMAIN_ID` and `ROS_LOCALHOST_ONLY=1` for CLI clients.

In RViz:

1. Select planning group **arm**, keep Start State at **current**, and choose
   Goal State **ready** or **look_left**. Click **Plan**, inspect the preview,
   then **Execute**. To set a Cartesian target by dragging, select **arm** and
   the toolbar **Interact** tool, then drag the cyan sphere at the gripper.
   This uses MoveIt's native interactive marker. Left-drag moves in the view
   plane; Shift-drag changes view depth. The marker can separate from the goal
   robot at unreachable targets; no custom sphere clamp is installed.
   The goal robot changes through collision-aware IK; the current
   robot stays still until **Plan** and **Execute**. The marker is enabled by
   **Displays → MotionPlanning → Planning Request → Query Goal State**; its
   **Interactive Marker Size** is 0.18 m. The **Joints** tab also supports joint
   targets. The four-DOF arm supports position-only IK; arbitrary six-DOF marker
   poses are not guaranteed. Unreachable/colliding drag targets are rejected.
2. Select **hand**, choose **open**, **half_open** or **min_closed**, then Plan and
   Execute. The right finger follows the left with multiplier -1. These are
   geometric aperture targets, not grasp-force control. **min_closed** uses the
   canonical vendor-model joint limit (+/-0.015 m), which still leaves about
   12 mm between the modeled fingertips. It does not mean fingertip contact.
3. **Stop** interrupts execution using MoveIt's `trajectory_execution_event`
   interface. In MoveIt 2.5 on Humble the separate ExecuteTrajectory action's cancellation
   request did not interrupt promptly in testing; do not rely on that cancel RPC.
   A stop can appear as PREEMPTED/aborted rather than successful completion.

The **Arm Servo** panel provides an optional live mode (off at startup):

1. With Servo off, use **arm → ready → Plan & Execute** to leave the straight
   initial pose. Keep the goal marker close to the actual gripper.
2. Check **启用 Servo**. With **arm + Interact**, left-drag the native cyan sphere
   in the view plane; Shift-drag changes view depth. The Mock arm follows through
   upstream MoveIt **PoseTracking + Servo**, without Plan/Execute on each update.
   Release the mouse to stop. Move gradually: targets more than 5 cm from the
   actual end effector are rejected. Four-DOF control tracks XYZ, allowing
   orientation drift; the original native marker can still show an unreachable
   target, and no custom endpoint clamp is installed.
3. Uncheck Servo to stop and return control to Plan/Execute. The original
   `arm_controller` JTC and the dedicated official position `servo_controller`
   are mutually exclusive. The gripper controller remains separate. Servo
   performs collision/singularity/limit checks; the panel displays its status.
   Lost mouse feedback (0.6 s), GUI heartbeat (0.8 s), or stale joint feedback
   (0.5 s) stops tracking; GUI/feedback loss also disables Servo.
4. Enter a name in the editable pose selection box and click **保存当前位姿**.
   This stores actual feedback joint values (including the fingers), XYZ,
   quaternion and timestamp in `~/.local/share/tony_slam/mock_arm_poses.yaml`.
   Existing names are listed; explicitly saving the same name overwrites it.
   Saving does not move the robot or store the unexecuted goal model. An empty
   name generates a timestamp name. This selector lists saved records; it does
   not execute or restore a record. The location can be changed with launch
   argument `saved_poses_file:=/absolute/path/poses.yaml`.

Servo configuration is `config/moveit/servo.yaml`: 50 Hz, official Butterworth
smoothing, position-only Float64MultiArray commands to
`/px100/servo_controller/commands`, upstream PoseTracking XYZ P gains 1.5 (I/D 0),
angular gains 0, and an XYZ drift mask set through the official Servo service.
Mouse feedback is transformed from RViz's fixed frame to `base_link`. The bridge
only manages UI inputs, controller ownership and pose storage; it implements no
replacement IK or joint-level motion controller. It only enables on verified
GenericSystem Mock hardware with fresh feedback and a live RViz panel.

Geometry still comes only from `urdf/robot.urdf`. The demo adds Mock interfaces,
finger mimic and named poses in memory, freezes all non-arm joints and anchors
the base in `world`; it preserves all 32 canonical collision shapes and the
reviewed SRDF collision exemptions. Arm-to-body/sensor and planning-scene
collisions remain checked. It does not change the navigation URDF or publish
odometry. Joint feedback is `/px100/joint_states`; controller actions are
`/px100/{arm_controller,gripper_controller}/follow_joint_trajectory`.

Configuration lives in `config/moveit/`: controller loop 50 Hz, position commands
and feedback, initial arm pose 0/finger half-opening 0.026 m, OMPL RRTConnect, KDL
position-only IK, default execution scaling 0.2. Mock mirrors commands ideally;
successful execution does not validate motor dynamics, payload or real grasping.
Optional missing object-recognition/octomap sensor messages do not prevent this
manual planning-scene demo; no camera perception is configured. Several fixed
visual links have their collisions merged into the preserved body envelopes.

Regression commands (never the physical robot domain):

```bash
PYTHONPATH=. python3 -m unittest discover -s tests -p test_arm_mock_description.py
ros2 launch tony_slam arm_moveit_demo.launch.py rviz:=false domain_id:=202
# Another terminal, with the same installation sourced:
ROS_DOMAIN_ID=202 ROS_LOCALHOST_ONLY=1 python3 tests/arm_mock_integration_check.py
```

The integration fixture checks actual MoveIt planning and execution through the
Mock controller, coupled finger feedback, position IK, self/world collisions,
and Stop holding position. It verifies the hardware plugin before commanding.
Direct controller commands bypass MoveIt's collision checking; use the
MotionPlanning interface for planning and execution.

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

`config/field_topological_route.yaml` describes the new field's ordered
outer corners and each leg's semantic landmarks. It contains no surveyed
positions or course lengths. The legacy route is in `config/topological_route.yaml`.
A single `topological_mission` node consumes the evolving map/TF,
extracts local wall structure internally, and sends a fixed Nav2 destination for each observed corner. While the next corner is unmapped, it sends a destination at the observed end of that leg. Recent `/scan_slam` returns supplement wall segments when a wall
is cropped or missing at an occupancy-grid edge; they never paint the map.
The task-specific Nav2 configuration prohibits unknown-space planning. Its
global costmap uses the live SLAM map. The local costmap uses current lidar
and inflation in odom, avoiding duplicate locally misaligned SLAM walls.
On the new field, both costmaps also use RGB-D observations to mark obstacles
below the laser plane, including the pedestals. No
Gazebo model, scene dimensions, fixture positions or truth pose is an input
to this robot node. The preferred endpoint offset from the wall and the autostart setting are in
`config/topological_control.yaml`.

The supported mission is the supplied course topology: an initially right-side
outer boundary, four ordered left turns, then return to the observed START.
Missing structure can delay selection of the next destination. An accepted navigation goal continues until Nav2 returns a result or a task takes over. This is not a general building exploration or semantic room-recognition
system. The final start pose and original nearby occupied structure are both
checked; a failed/finished/canceled task requires full reset before another lap.

In the new field, STOP and lights may be placed or removed from the Traffic
Test panel at any time. A STOP detection pauses base movement until a healthy
frame confirms that the sign is gone. Red pauses movement until green is
confirmed. Neither event is required to advance the route. The old automatic
fixture sequence is available with `legacy_scene:=true`.

Headless/scaled checks use the same symbolic route:

```bash
ROS_DOMAIN_ID=95 ROS_LOCALHOST_ONLY=1 ros2 launch tony_slam topological_test.launch.py \
  gui:=false rviz:=false scenario_enabled:=false gazebo_master_uri:=http://127.0.0.1:11371
# In another sourced terminal with the same domain:
ROS_DOMAIN_ID=95 ROS_LOCALHOST_ONLY=1 python3 tests/topological_scenario_check.py --start
```

`scene_scale_x`/`scene_scale_y` change only the simulator and fixture geometry.
The legacy halfway-trigger check (`--events`) requires `legacy_scene:=true`
and `scenario_enabled:=true`.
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

`gazebo_course.launch.py` and `slam_navigation.launch.py` default to the
three-obstacle field defined in `config/field_scene.yaml`. Its interior is
4.235 × 5.34 m. At default scale, the east and west driving aisles beside
the two lower obstacles each have 0.865 m clear width. The closed walls and three obstacles stand 0.6413 m above
the floor, 0.15 m above the robot in its default pose. The robot starts near
(1.21, 1.73), facing west.

```bash
ros2 launch tony_slam gazebo_course.launch.py show_collisions:=false
```

The pickup pedestal at the upper left is 155 mm in diameter and 56 mm high.
It holds the yellow workpiece exported from `物块.slvs`. The STL is centered
and converted from millimeters to meters. Its dynamic collision model uses
two plates and a center shaft matching the CAD model. The placement pedestal
at the bottom has the same diameter and height as the pickup pedestal.
STOP and signal locations are stored
in the scene configuration. The traffic test panel can place the test props.

`topological_test.launch.py` uses the new field by default. Starting in the
northeast while facing west, it follows the north, west, south and east
boundary segments and returns to the observed start. The north leg lists
pickup and the south leg lists placement. Traffic signs can appear on any leg.
The planned landmarks for the active leg are
published in `/mission/state`. The pickup and placement labels describe
the route. They do not trigger a grasp or release in this navigation test.

Use `full_course_test.launch.py` for the new field with a mobile arm. The
task uses the top marker to select a pickup face and fits the bowl center
from RGB-D without assuming that the bowl is centered on the black tape.
It stores the latest observations in odom and uses odometry for the final
approach after the target leaves view. RViz displays these observations and
the docking pose. `config/field_task.yaml` contains the two trial docking
distances and candidate open-loop arm angles in radians. These are
simulation calibration inputs. Use `legacy_scene:=true` for the previous
box manipulation and parking experiment.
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

## Topology destinations and Nav2 execution

The mission sends an ordinary fixed `NavigateToPose` request for each destination.
Nav2 owns the global path, replanning, RPP tracking and recovery. Traffic holds
pause navigation through the action proxy and resume with the same destination.
The mission confirms a corner on Nav2 success and submits the recorded start
as the final destination. The full course publishes its measured footprint to
both costmaps while travelling and switches to the chassis outline for workcell operations.

Gazebo's encoder plugin reports the magnitude of forward speed even during
reverse travel. `signed_wheel_odometry` preserves its pose, stamps and
covariances and restores the speed sign from consecutive encoder displacement
projected onto the encoder heading. The plugin publishes `/wheel/odometry_raw`;
EKF still consumes `/wheel/odometry`. No simulator truth or commanded velocity
is used to infer motion. This is required for closed-loop smoothing and backup.

完整课程整合说明与当前验证状态：[Docs/full_course/README.md](Docs/full_course/README.md)。
