# Gazebo course presentation — 2026-10-23

## Loaded scene

- Gazebo Classic 11.10.2, model `tony_slam_robot`, world `tony_course`.
- START pose: (-1.901803, 3.055563, 0.0178) m, yaw=3.141593 rad. Live `gz model -p` reports the equivalent normalized yaw -pi.
- Floor collision top z=0.020 m; caster local minimum z=0.0022 m; base z=0.0178 m places the caster on the floor. Original drive-wheel/caster bottom mismatch of 2.25 mm remains unchanged.
- Original scene exclusions and 0.710 m START corridor remain in place.

## Geometry pipeline and checks

`gazebo_course.launch.py` merges `robot.urdf` visuals with `robot_collision.urdf` collisions using the original link names, resolves mesh URIs, and makes a fixed-joint static runtime copy. Gazebo's own `gz sdf -p` converter reduces fixed joints and produces one static body while retaining all 21 visuals and all 884 colliders. Repository URDF joint types and geometry are preserved.

The model is embedded in a temporary world at START before server startup, avoiding asynchronous spawn timing. Camera setup provides a course overview; normal Gazebo navigation can inspect the robot closely. Robot collisions are displayed via the native `show_collision` request, as used by [Gazebo's GUI](https://github.com/gazebosim/gazebo/blob/gazebo11/gazebo/gui/MainWindow.cc).

Live model query confirmed:

- `is_static: true` and the START position above.
- 884 `collision` records.
- Base collider is CYLINDER, radius approximately 0.16742 m, length approximately 0.082835 m, local center z approximately 0.053283 m (Gazebo converter text precision).
- GUI screenshot confirms robot visuals, collision overlay, and course geometry loaded.

Package build and `git diff --check` succeeded. Runtime scene for this run: `/tmp/tony_slam_gazebo_2xmaf1nb/course_with_robot.world`; runtime live model query: `/tmp/tony_gazebo_live_model.txt` (temporary evidence, not source assets).

## Environment and scope

The first launch with ROS Gazebo init/factory/force plugins stalled before world loading. Stopped that attempt and used native Gazebo processes with `GAZEBO_IP=127.0.0.1`, `GAZEBO_MASTER_URI=http://127.0.0.1:11345`, and local model resources. The native run loaded successfully. This entry point provides a fixed initial-pose presentation with actual collision geometry; it does not simulate driving, actuated joints, sensors, or ROS simulation endpoints.
