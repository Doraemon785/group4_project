# Active Context

## Current focus
Gazebo course presentation with the reviewed collision model at START.

## Current Gazebo presentation (2026-10-23)
- Opened Gazebo Classic 11.10.2 with the complete course and `tony_slam_robot` at x=-1.901803, y=3.055563, z=0.0178 m, yaw=pi (faces left). Live Gazebo model query confirms pose and all 884 collision shapes. Robot collision overlay is enabled.
- Launch merges original visuals with `robot_collision.urdf` colliders by link, resolves mesh URIs, freezes joints only in a runtime static presentation copy, converts through `gz sdf -p`, and embeds the model before world load. Conversion retains all 21 visuals and 884 colliders. Repository joint types remain unchanged.
- Direct native gzserver/gzclient loading avoids a local ROS initialization hang; local Gazebo transport uses 127.0.0.1:11345. This presentation does not expose ROS simulation services, controllers, or sensor streams.
- Floor top is z=0.02 m; caster minimum is 0.0022 m relative to base, hence base z=0.0178 m. Next: user review of robot/scene geometry; motion simulation would need a separate control/dynamics setup.
- Run evidence: [Gazebo presentation audit](gazebo_presentation_2026-10-23.md).

## Current accepted chassis geometry (supersedes earlier audits)
- User rejected segmented lower colliders and requested a single thinner cylinder. Top/radius retained; bottom raised to z=11.865008165 mm to match the original side silhouette at the drive-wheel centerline. Cylinder thickness=82.835016835 mm, center z=53.282516583 mm; wheel exposure=7.415008165 mm on both sides. All original wheel geometry/joints retained.
- RViz chassis is opaque again, and both preview roots rotate pi/2 for a side view at equal camera depth. No segmented mesh remains referenced. The full curved original lower silhouette is approximated by a flat cylinder underside; partial overlap with the upper tires remains by this accepted simplification. See [exposure audit](chassis_wheel_exposure_2026-10-23.md).
- Next: review the single-cylinder wheel exposure in the reloaded RViz comparison.
- Completed: generated/installed single-cylinder descriptions verified; wheel geometry and all 57 source joint parameter sets preserved; package build succeeded and RViz reloaded with both RobotModel displays reporting OK.

## Latest wheel height audit (2026-10-23)
- Checked original visual/collision, generated collision, and installed collision URDFs including all parent transforms. Drive wheels: center z=40.20 mm, bottom=4.45 mm, top=75.95 mm. Caster: center=12.20 mm, bottom=2.20 mm, top=22.20 mm. Visual/collision height difference is 0.
- Source model's caster lowest point is 2.25 mm below drive-wheel lowest points with a level chassis; this is already present in the original visual geometry. No wheel parameters changed. See [wheel height audit](wheel_alignment_audit_2026-10-23.md#wheel-height-audit).

## Latest chassis height audit (2026-10-23)
- Independently loaded original visual DAE meshes with Assimp using RViz's import convention. Body z=2.227674705–94.700026792 mm; collision cylinder z=2.227675000–94.700025000 mm in `base_link`. Heights agree within 0.00001 mm. Bumper stays inside the same height range.
- Wheel z=[4.45, 75.95] mm is enclosed by the solid cylinder: the wheel overlap comes from filling recesses with a cylinder, rather than a vertical offset. Geometry remains unchanged. See [chassis height audit](chassis_height_audit_2026-10-23.md).

## Latest alignment review (2026-10-23)
- Wheel colliders now copy their visual origins and geometry directly during generation. Numerical checks show identical visual/collision geometry and zero transform difference for both drive wheels and the caster; parent joint transforms are retained. The source wheel colliders already matched, so this makes that relationship explicit rather than shifting the wheels.
- Chassis remains the aligned simplified cylinder. RViz comparison yaw=0 and a correctly structured focal point put both models at equal camera depth. Details: [wheel alignment audit](wheel_alignment_audit_2026-10-23.md).
- Next: user review of the updated wheel comparison in RViz.

## Recent result
- Added a Gazebo Classic SDF course world, proportional scene parameter YAML, and a launch file that starts Gazebo and spawns the packaged robot URDF at the START approach.
- Excluded the traffic signal, STOP sign, PICK/PLACE task areas/props, and boxes as requested.
- Anchored the clear START corridor between outer north wall and Park north wall to exactly 0.710 m (twice the 0.355 m measured base-plus-bumper diameter); rescaled the whole course from this 28 px gap.
- Set wall/obstacle height to 0.662 m using the URDF lidar plane at about 0.512 m plus 0.15 m. Park pink area is empty floor inside U-shaped black walls; robot start yaw faces left (pi).

## Constraints and validation
- Scene dimensions remain image-derived estimates, not surveyed measurements.
- Robot URDF has no Gazebo drive, sensor, or ros2_control plugins. Gazebo launch presents a static zero-joint runtime model with the reviewed collision geometry; no motion control is configured.
- Base-plus-bumper collision radial extent is 0.17750 m, diameter 0.35500 m; Start corridor is 0.710 m. Current robot start pose is (-1.901803, 3.055563, 3.141593).
- Gazebo Classic 11.10.2 and ROS Humble Gazebo integration are installed. `colcon build --packages-select tony_slam` succeeds.
- RViz comparison uses two RobotModel displays under `comparison_world`: visual robot at y=-0.9 m and collision-geometry preview at y=+0.9 m. Collision-only link names carry `_collision`, so no RViz TF prefix is needed. Launch-time descriptions fix all joints at zero to publish complete static TF without a joint-state publisher; source URDF joint types remain unchanged. The RViz-only preview adds colored visual copies of each collision shape without altering `urdf/robot_collision.urdf`.

- Collision-only URDF generated: PX100 arm per-link convex meshes retained; chassis uses the current thinner single cylinder described above; wheel poses/cylinders and caster sphere retained; pan-tilt/D435 source per-link collision meshes and lidar cylinder retained.
- Superseded visibility workaround: alpha=0.38 made the old full-height cylinder translucent but did not change geometry. Current chassis preview is opaque with a raised physical underside.
- Added an RViz launch/config to overlay visual and collision-only robot models in a shared neutral pose.
- Re-scaled course so START corridor is 0.710 m, twice the measured 0.355 m base-plus-bumper diameter.
- Current RViz comparison window should show the visual robot on the left and pure collision geometry on the right; launch with `ros2 launch tony_slam rviz_collision_compare.launch.py`.
