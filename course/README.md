# Course mission and map model

This folder packages the current course task specification and the robot-side map/topology configuration alongside the whole-robot description.

## Contents

- `course.yaml`: mission sequence and completion criteria. The sequence is START → STOP → PICK → TRAFFIC → PLACE → PARK → START. It includes the 0.30 m STOP front-envelope gap and task timing/acceptance values.
- `course_topology.json`: extracted `course_topology` section from the adaptive runtime configuration. It defines directions and task-region relationships relative to the guaranteed start heading; it contains no fixed metric station coordinates.
- `nav2_params.yaml`: current Nav2 planner, controller, costmap, and filter configuration snapshot used by the framework integration.

## How the task and map model work

The mission executor owns task order and semantic completion. `CourseTopology` initializes a course frame from the accepted SLAM start pose plus the externally guaranteed start direction. It uses fresh robot observations (SLAM pose and measured scans) to determine observed corridor/portal permissions. It does not load the simulator's fixture coordinates as navigation goals.

The current occupancy map is built at runtime from robot observations; this package does not include a fabricated or simulator-truth occupancy grid. The framework publishes the observed structural map on `/tony/observed_navigation_map`. It rasterizes course route permissions into `/tony/course/keepout_mask` and publishes filter metadata on `/tony/course/filter_info`. Nav2's global costmap consumes these through `StaticLayer` and `KeepoutFilter`; scan and depth obstacle layers provide observed obstacle evidence. The mission executor sends Nav2 one current goal at a time through `NavigateToPose`. Nav2 does not own the START→…→START task sequence.

The keepout mask is a route/task constraint, not an occupancy map and not a replacement for footprint collision checks. Actual runtime map, mask, and sensor data are transient and are intentionally not included in this ROS description package.

## Provenance

`course.yaml` is copied from `robot124/isaac_course_adaptive/mission_specs/course.yaml`.
`course_topology.json` is extracted from `robot124/isaac_course_adaptive/configs/adaptive.json` at `course_topology`.
`nav2_params.yaml` is copied from `robot124/isaac_course_adaptive/framework/nav2_params.yaml`.
SHA-256 hashes and source paths are recorded in `course_manifest.json`.
These are reference snapshots; copying them here does not make this package a standalone Nav2 launch/runtime package.


## Gazebo scene reconstruction

The separate `gazebo/course_world.sdf` is an initial visual/physical reconstruction from the supplied course diagram. It omits the traffic signal, STOP sign, PICK/PLACE props, and boxes. The Park pink area is open floor enclosed by a U-shaped set of black walls; the adjacent gray block is modeled as solid. Its metric scale is anchored to the 0.710 m clear gap between the north boundary inner face and Park north wall outer face (twice the measured base-plus-bumper diameter); remaining dimensions are proportional estimates from the image. The robot starts centered in this corridor and faces left to match the map arrow. Internal obstacle and perimeter wall heights are 0.662 m, about 0.1507 m above the lidar housing top at the current START placement. No measured course dimensions were available.
