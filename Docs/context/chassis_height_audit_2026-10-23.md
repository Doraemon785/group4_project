# Chassis height audit — 2026-10-23

Historical record: the cylinder dimensions here describe the earlier full-height envelope. The user subsequently selected a thinner single cylinder with a raised underside; see [current wheel exposure](chassis_wheel_exposure_2026-10-23.md). Original visual mesh measurements below remain valid.

All heights below are in `base_link`, not an assumed ground frame. No robot geometry or joint parameters changed during this audit.

## Method

Loaded the original DAE meshes using the installed Assimp library, with `AI_CONFIG_IMPORT_COLLADA_IGNORE_UP_DIRECTION=true` and the same import flags as [RViz Humble's Assimp loader](https://github.com/ros2/rviz/blob/humble/rviz_rendering/src/rviz_rendering/mesh_loader_helpers/assimp_loader.cpp). Accumulated parent-to-child scene node transforms and transformed every mesh vertex. Then applied the URDF visual/link translation z=0.0392 m. The body's URDF yaw rotation does not change vertex heights. The bumper has the same z translation via `bumper_joint`.

This is an independent measurement of the visual mesh, rather than reusing the generated convex collision mesh bounds. Source and installed collision URDFs contain the same cylinder parameters.

## Results

| Geometry | Bottom z (mm) | Top z (mm) | Height (mm) | Vertical center (mm) |
|----------|---------------|------------|-------------|----------------------|
| body_visual.dae | 2.227674705 | 94.700026792 | 92.472352087 | 48.463850749 |
| Collision cylinder | 2.227675000 | 94.700025000 | 92.472350000 | 48.463850000 |
| bumper_visual.dae | 23.184882012 | 93.900002074 | 70.715120062 | 58.542442043 |

The cylinder/body height difference is -0.000002087 mm; bottom/top differences are +0.000000295 / -0.000001792 mm, caused by rounded parameters and floating-point loading. The bumper also lies within the body's vertical bounds, so including it does not alter the assembly's overall height.

The drive wheel centers are z=40.2 mm, radius=35.75 mm, giving z=[4.45, 75.95] mm. This entire range is inside the solid chassis cylinder. The cylindrical envelope also covers the wheel locations horizontally; the overlap is a consequence of using a full cylinder that fills the wheel recesses. RViz alpha=0.38 reveals that overlap but does not change collision shape.

Conclusion: chassis visual and cylindrical collider height/vertical position agree to numerical precision. Full-cylinder simplification still overlaps the independent wheel volumes.
