# Progress

## Initial repository setup
- Initialized Git on `main` and committed the robot description, course configuration, and mesh assets as `cb3df34` (`Add robot configuration and course information`).

## Gazebo scene reconstruction
- In progress: created a first-pass Classic Gazebo SDF world, proportional scene parameters, and launch file to place the robot at START.
- Exclusions: traffic signal, STOP sign, PICK/PLACE task objects and boxes.
- Installed Gazebo Classic 11.10.2 and ROS Humble Gazebo integration. `colcon build --packages-select tony_slam` succeeds. The launch starts server/client and reports `Successfully spawned entity [tony_slam_robot]` at the configured START pose. Visual review and metric refinement remain pending.


## Collision geometry and RViz comparison
- Gazebo presentation completed (2026-10-23): course and reviewed collision-bearing robot loaded natively at START, live pose and 884 colliders verified, collision overlay enabled. Runtime static copy retains all 21 original visuals; source joints preserved. Corrected base placement z to 0.0178 m. [Run evidence](gazebo_presentation_2026-10-23.md).
- Current accepted refinement (2026-10-23): user rejected the six-segment lower-body design. Restored ONE cylinder and raised its bottom to 11.865008165 mm, matching original side-view wheel-centerline exposure of 7.415008165 mm. Top/radius and all wheel/joint parameters retained; opaque side-view preview restored. [Measurement and limitation](chassis_wheel_exposure_2026-10-23.md).
- Wheel height audit (2026-10-23): original/generated/installed descriptions agree exactly with wheel visuals. Found original caster lowest point 2.25 mm below drive-wheel lowest points with a level chassis; recorded without changing wheel positions. See [audit](wheel_alignment_audit_2026-10-23.md#wheel-height-audit).
- Independently verified chassis visual/cylinder height via Assimp (2026-10-23): vertical bounds match within 0.00001 mm; bumper does not extend those bounds. Recorded the remaining solid-envelope/wheel overlap in [height audit](chassis_height_audit_2026-10-23.md). No geometry change.
- Wheel alignment review (2026-10-23): generator directly copies wheel visual geometry/origins; checked both drive wheel and caster transform chains with zero error. Corrected RViz focal-point YAML and used a view with equal camera depth for both robots. See [audit](wheel_alignment_audit_2026-10-23.md).
- Implemented a generated collision-only URDF with requested coarse body/sensor colliders and retained detailed PX100 collision decompositions.
- Added a two-model RViz comparison with neutral joint states and separate root transforms under `comparison_world`. Collision-only links have `_collision` suffixes to avoid TF-prefix ambiguity. Missing Interbotix texture path is replaced by neutral gray in launch-time visual description only.
- Corrected the chassis envelope to the measured source body mesh bounds (z=0.00223–0.09470 m), removing a 6.65 cm upward offset. Wheel joint origins/collision geometry stay unchanged. Removed the oversized pan-tilt/D435 cylinder and retained their source per-link collision meshes.
- Fixed the RViz model frame issue by suffixing collision link names and freezing movable joints at zero in launch-time descriptions only. This gives both static comparison models a complete TF tree without depending on `/joint_states`. RViz colors render-only copies of the exact collision shapes by component so wheels and sensors can be distinguished.
- Corrected scene corridor scale from the measured collision envelope: Create3 base+bumper diameter about 0.355 m, corridor 0.710 m.
