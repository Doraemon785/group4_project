# Project Brief

`tony_slam` is a ROS 2 package containing a whole-robot URDF/SRDF and meshes for a Create3 base, PX100 arm/gripper, pan-tilt assembly, camera, and lidar. It also packages a course task specification and Nav2 configuration snapshot. The current requested work is to create an initial Gazebo scene from a user-provided course diagram, excluding task props (traffic light, STOP sign, PICK/PLACE objects and boxes).

The supplied map image is the only current scene geometry source. Metric scale is anchored to the START approach corridor at twice the robot base diameter; all other dimensions are proportional estimates pending measured dimensions.
