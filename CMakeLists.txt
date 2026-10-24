cmake_minimum_required(VERSION 3.8)
project(tony_slam)

find_package(ament_cmake REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(gazebo_plugins REQUIRED)
find_package(gazebo REQUIRED)
find_package(robot_localization REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(diagnostic_updater REQUIRED)
find_package(angles REQUIRED)
find_library(ROBOT_LOCALIZATION_CORE rl_lib
  HINTS "${robot_localization_DIR}/../../../lib" REQUIRED)

# Shared simulation adapters use the installed driver and EKF implementations.
add_library(tony_reset_safe_diff_drive SHARED src/reset_safe_diff_drive.cpp)
target_compile_features(tony_reset_safe_diff_drive PRIVATE cxx_std_17)
target_include_directories(tony_reset_safe_diff_drive PRIVATE ${GAZEBO_INCLUDE_DIRS})
target_link_directories(tony_reset_safe_diff_drive PRIVATE ${GAZEBO_LIBRARY_DIRS})
target_link_libraries(tony_reset_safe_diff_drive ${GAZEBO_LIBRARIES})
ament_target_dependencies(tony_reset_safe_diff_drive gazebo_ros gazebo_plugins)
install(TARGETS tony_reset_safe_diff_drive LIBRARY DESTINATION lib)

add_executable(reset_safe_ekf_node src/reset_safe_ekf_node.cpp)
target_compile_features(reset_safe_ekf_node PRIVATE cxx_std_17)
ament_target_dependencies(reset_safe_ekf_node robot_localization rclcpp rosgraph_msgs
  tf2 tf2_ros nav_msgs sensor_msgs std_srvs diagnostic_updater angles)
target_link_libraries(reset_safe_ekf_node Eigen3::Eigen ${ROBOT_LOCALIZATION_CORE})
install(TARGETS reset_safe_ekf_node DESTINATION lib/${PROJECT_NAME})

# Explicit lists keep local archives and unrelated files out of the package.
install(DIRECTORY urdf meshes DESTINATION share/${PROJECT_NAME})
install(FILES
  gazebo/course_world.sdf
  gazebo/drive_plugins.sdf
  gazebo/imu_sensor.sdf
  gazebo/laser_sensor.sdf
  DESTINATION share/${PROJECT_NAME}/gazebo)
install(FILES
  config/course_scene.yaml
  config/ekf.yaml
  config/nav2_slam.yaml
  config/slam_toolbox.yaml
  DESTINATION share/${PROJECT_NAME}/config)
install(FILES
  launch/gazebo_course.launch.py
  launch/rviz_collision_compare.launch.py
  launch/slam_navigation.launch.py
  DESTINATION share/${PROJECT_NAME}/launch)
install(FILES
  rviz/collision_compare_side_by_side.rviz
  rviz/slam_navigation.rviz
  DESTINATION share/${PROJECT_NAME}/rviz)
install(PROGRAMS
  scripts/publish_zero_joint_states.py
  scripts/click_to_nav_goal.py
  DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS
  scripts/generate_collision_urdf.py
  DESTINATION share/${PROJECT_NAME}/scripts)
install(FILES model_manifest.json README.md DESTINATION share/${PROJECT_NAME})

ament_package()
