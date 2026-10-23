# Single-cylinder wheel exposure — 2026-10-23

## Accepted requirement

User explicitly replaced the segmented lower-body approach with a single cylinder: retain its top and radius, reduce thickness by raising its bottom until wheel exposure matches the original 3D model. Preserve all wheel positions. This supersedes the earlier full-height cylinder audit and the rejected six-convex-segment implementation.

## Measurement convention

Original drive wheels are cylinders of radius 35.75 mm and thickness 15 mm, centered at (0, +/-116.5, 40.2) mm in `base_link`; their outer tire side planes are y=+/-124 mm. Tire minimum z=4.45 mm.

Loaded `body_visual.dae` with installed Assimp using RViz's COLLADA up-direction convention; applied all node transforms, the URDF yaw=pi/2, and z translation=39.2 mm. Intersected its triangles with the vertical plane x=0 (the drive-wheel centerline). For each side, restricted these segments to the shell outside the tire side plane (y<=-124 mm or y>=124 mm) and measured the lowest z. Both sides give 11.865008164862 mm. This is the lower boundary hiding the tire in a lateral orthographic view at its centerline; it is not the global mesh minimum nor the inner wheel-recess ceiling.

Original centerline tire exposure: 11.865008164862 - 4.45 = **7.415008164862 mm**.

## Current geometry

| Parameter | Value (mm) |
|-----------|------------|
| Cylinder radius | 167.419780000 |
| Top z | 94.700025000 |
| Bottom z | 11.865008165 |
| Thickness | 82.835016835 |
| Center z | 53.2825165825 |
| Drive-wheel centerline exposure | 7.415008165 |

Relative to the old full-height cylinder, the underside rises by 9.637333165 mm, and its top remains fixed. The original model's global minimum z=2.227674705 mm comes from lower local geometry and is intentionally excluded from this thinner approximation.

## Validation and limits

- Generated base has exactly one cylinder and no segmented mesh references.
- Original wheel primitive dimensions and all 57 source joint types/origins/axes/limits are preserved.
- Calculated cylinder bottom/top and centerline wheel exposure match the values above within 1e-12 m.
- Cylinder radius and top remain fixed; the rejected generated segment meshes were removed.
- Opaque RViz preview (alpha=1) shows the actual raised underside. Both preview roots share yaw=pi/2 for the side comparison, which does not alter source joint geometry.
- Default camera pitch=0 and focal z=40 mm provide a near-ground side view. A downward view can hide a 7.4 mm protruding tire behind the outer rim even when that tire extends below the shell.
- `colcon build --packages-select tony_slam` succeeded. Relaunched RViz and visually confirmed both RobotModel display statuses are OK; the raised underside is opaque.

A flat cylinder underside matches the measured centerline exposure, not every point of the curved/stepped original shell silhouette. Upper tire portions still overlap the coarse solid cylinder. This is the user-selected simplified model, not a claim of reproducing wheel recesses or removing all body-wheel overlap.
