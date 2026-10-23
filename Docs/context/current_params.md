# Current Scene and Collision Parameters

Scene scale remains an image-derived estimate, but its corridor anchor comes from the robot collision assets:

- Create3 base collision max radial extent: 0.16742 m.
- Bumper collision max radial extent: 0.17750 m; combined base-plus-bumper diameter used for sizing: 0.35500 m.
- START corridor clear width: 0.710 m (2 × 0.355 m).
- Image scale: 0.025357368 m/px using the 28 px clear gap.
- Interior dimensions: 9.4076 × 6.9986 m (estimated from the supplied map image).
- Wall and obstacle height: 0.662 m. Corrected height reference: laser_link z=0.478 m relative to base, lidar housing top z=0.4935 m relative to base; at the current start placement the housing top is world z=0.5113 m, about 0.1507 m below the wall top.
- Robot start pose: x=-1.901803 m, y=3.055563 m, z=0.0178 m, yaw=3.141593 rad. Floor top z=0.020 m; caster bottom z=0.0022 m in base coordinates.
- Gazebo presentation model: static zero-joint pose, 21 original visuals + 884 reviewed collision shapes. `show_collisions=true` by default. Local Gazebo transport: GAZEBO_IP=127.0.0.1, GAZEBO_MASTER_URI=http://127.0.0.1:11345; no ROS simulation system plugins.

Collision-only model parameters (`urdf/robot_collision.urdf`):

- Current chassis: ONE cylinder, radius=0.16741978 m, length=0.082835016835 m, center z=0.0532825165825 m. Bottom z=0.011865008165 m; top z=0.094700025 m. User requested a thinner cylinder with a raised bottom, superseding the full-height envelope and the rejected segmented lower-body proposal.
- Wheel exposure reference: original body side silhouette at x=0, beyond tire outer faces y=+/-0.124 m, has lower edge z=0.011865008164862 m on both sides. Tire bottom z=0.00445 m -> exposed height=0.007415008165 m at the wheel centerline. Preserve top/radius and original wheel joint locations. Details: [exposure audit](chassis_wheel_exposure_2026-10-23.md).
- Original body global z bounds remain 0.002227674705–0.094700026792 m. The earlier [height audit](chassis_height_audit_2026-10-23.md) describes the superseded full-height cylinder; the current thinner approximation intentionally omits low local features and retains partial overlap with upper wheel portions.
- Wheels: retain existing radius 0.03575 m, length 0.015 m cylinders.
- Wheel collider origins and geometry are copied directly from the corresponding visual elements by the generator. Left/right centers in `base_link`: (0, +0.1165, 0.0402) / (0, -0.1165, 0.0402) m; both cylinder axes lie along Y via their existing parent joints. No additional collision rotation is applied.
- Front caster: retain 0.01 m sphere.
- Wheel height verification in `base_link`: drive wheel center/bottom/top=40.20/4.45/75.95 mm; caster=12.20/2.20/22.20 mm. Original visual, original collision, generated collision, and installed collision descriptions match exactly. Original caster bottom is 2.25 mm below the drive-wheel bottoms for a level chassis. Parameters unchanged.
- Pan-tilt and D435: retain their source per-link convex collision meshes; remove the added large envelope cylinder.
- Lidar: retain radius 0.038 m, length 0.041 m cylinder and its existing z=-0.005 m local offset.
- PX100 arm links and fingers: preserve existing per-link convex mesh decompositions for visual alignment review.
- RViz collision preview: chassis alpha=1 (opaque); preview roots both yaw=pi/2 for a lateral wheel view. Collision shapes and source joint coordinates remain in original robot frames.
- RViz comparison camera: yaw=0, pitch=0, focal point=(0, 0, 0.04) m. Near-ground side view reveals the small tire portion beneath the shell; both robot roots have identical camera depth.
