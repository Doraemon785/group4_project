# Wheel alignment audit — 2026-10-23

Wheel measurements below remain valid. Its earlier chassis-envelope dimensions were superseded by the [thinner single-cylinder wheel exposure design](chassis_wheel_exposure_2026-10-23.md).

Compared `urdf/robot.urdf` visual elements with generated `urdf/robot_collision.urdf` collision elements before applying the intentional side-by-side root offsets.

| Link | Center in base_link (m) | Shape | Visual/collision transform difference |
|------|-------------------------|-------|---------------------------------------|
| left_wheel | (0, 0.1165, 0.0402) | cylinder r=0.03575, length=0.015 m | 0 |
| right_wheel | (0, -0.1165, 0.0402) | cylinder r=0.03575, length=0.015 m | 0 |
| front_caster_link | (0.125, 0, 0.0122) | sphere r=0.01 m | 0 |

Origins and primitive parameters are identical. Full zero-pose parent-chain matrices are equal within 1e-12; measured maximum matrix element difference is 0. Wheel cylinder axes are along Y: the existing wheel-drop parent joints supply the -pi/2 rotation about X. Adding another rotation in the collision origin would misalign them.

The source colliders already matched these visuals. The generator now copies visual geometry/origins explicitly to preserve that relationship on regeneration. Source joints remain movable; the RViz launch freezes both copies at the same zero pose.

Chassis remains a cylinder (r=0.16741978 m, length=0.09247235 m, center z=0.04846385 m). It overlaps wheel volumes as a coarse envelope; its RViz-only alpha remains 0.38 for visibility. This review does not remove that envelope overlap.

## Wheel height audit

Evaluated the original visual and collision elements, generated collision URDF, and installed collision URDF. Applied each shape's local origin and the full zero-pose parent-joint transform chain into `base_link`. Units below are mm. Each entry matches across all four descriptions; maximum numerical height difference is 0.

| Wheel | Center z | Bottom z | Top z | Vertical size |
|-------|----------|----------|-------|---------------|
| left_wheel | 40.20 | 4.45 | 75.95 | 71.50 |
| right_wheel | 40.20 | 4.45 | 75.95 | 71.50 |
| front_caster_link | 12.20 | 2.20 | 22.20 | 20.00 |

For a cylinder with unit axle vector `a`, radius `r`, and axial length `L`, the vertical half-extent is `r*sqrt(1-a_z^2) + L/2*abs(a_z)`. Both drive-wheel axles are along Y, so their 15 mm thickness is horizontal and their 71.5 mm diameter determines vertical size. Wheel spin about their cylinder axes does not alter this result. The caster is a fixed 10 mm radius sphere.

The original visual wheel shapes are primitives (cylinders/sphere), not separate detailed wheel meshes. No collision height correction is indicated relative to those visuals. However, for a level `base_link`, the caster's bottom is 2.25 mm below the drive-wheel bottoms. Thus all three lowest points are not coplanar in the source model itself. This is distinct from visual/collision alignment; no installation height or joint value was changed during this audit.

These are description-derived measurements. An attempted live TF query did not complete and was stopped; no live TF result is used in this audit.

Comparison view yaw changed from 0.65 to 0, putting both robot roots at equal camera depth. Focal point changed from an unparsed semicolon string to an XYZ mapping (0, 0, 0.28). Package build succeeded after regeneration.
