cmake_minimum_required(VERSION 3.8)
project(tony_slam)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(tony_slam_traffic)
ament_python_install_package(tony_slam_arm)
find_package(gazebo_ros REQUIRED)
find_package(gazebo_plugins REQUIRED)
find_package(gazebo REQUIRED)
find_package(robot_localization REQUIRED)
find_package(rclcpp REQUIRED)
find_package(interbotix_xs_msgs REQUIRED)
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

find_package(gazebo_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED)
add_library(tony_topology_bt SHARED src/topology_bt.cpp)
target_compile_features(tony_topology_bt PRIVATE cxx_std_17)
target_compile_definitions(tony_topology_bt PRIVATE BT_PLUGIN_EXPORT)
ament_target_dependencies(tony_topology_bt rclcpp std_msgs behaviortree_cpp_v3)
install(TARGETS tony_topology_bt LIBRARY DESTINATION lib)
find_package(rviz_common REQUIRED)
find_package(rviz_default_plugins REQUIRED)
find_package(rviz_rendering REQUIRED)
find_package(pluginlib REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)
find_package(moveit_servo REQUIRED)
find_package(controller_manager_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)
add_executable(arm_servo_bridge src/arm_servo_bridge.cpp)
target_compile_features(arm_servo_bridge PRIVATE cxx_std_17)
ament_target_dependencies(arm_servo_bridge moveit_servo controller_manager_msgs rclcpp std_msgs std_srvs)
target_link_libraries(arm_servo_bridge moveit_servo::pose_tracking yaml-cpp)
install(TARGETS arm_servo_bridge DESTINATION lib/${PROJECT_NAME})
add_library(tony_arm_servo_panel SHARED src/arm_servo_panel.cpp)
target_compile_features(tony_arm_servo_panel PRIVATE cxx_std_17)
ament_target_dependencies(tony_arm_servo_panel rviz_common pluginlib rclcpp std_msgs std_srvs)
target_link_libraries(tony_arm_servo_panel Qt5::Widgets)
pluginlib_export_plugin_description_file(rviz_common arm_servo_plugins.xml)
install(TARGETS tony_arm_servo_panel LIBRARY DESTINATION lib)
add_library(tony_arm_real_panel SHARED src/arm_real_panel.cpp)
target_compile_features(tony_arm_real_panel PRIVATE cxx_std_17)
ament_target_dependencies(tony_arm_real_panel rviz_common pluginlib rclcpp std_msgs std_srvs)
target_link_libraries(tony_arm_real_panel Qt5::Widgets)
pluginlib_export_plugin_description_file(rviz_common arm_real_plugins.xml)
install(TARGETS tony_arm_real_panel LIBRARY DESTINATION lib)
add_library(tony_traffic_test_panel SHARED src/traffic_test_panel.cpp)
target_compile_features(tony_traffic_test_panel PRIVATE cxx_std_17)
ament_target_dependencies(tony_traffic_test_panel rviz_common rviz_default_plugins
  rviz_rendering pluginlib rclcpp std_msgs std_srvs)
target_link_libraries(tony_traffic_test_panel Qt5::Widgets)
pluginlib_export_plugin_description_file(rviz_common traffic_plugins.xml)
install(TARGETS tony_traffic_test_panel LIBRARY DESTINATION lib)
add_library(tony_arm_direct_slider_panel SHARED src/arm_direct_slider_panel.cpp)
target_compile_features(tony_arm_direct_slider_panel PRIVATE cxx_std_17)
ament_target_dependencies(tony_arm_direct_slider_panel rviz_common pluginlib rclcpp sensor_msgs std_msgs std_srvs interbotix_xs_msgs)
target_link_libraries(tony_arm_direct_slider_panel Qt5::Widgets)
pluginlib_export_plugin_description_file(rviz_common arm_direct_slider_plugins.xml)
install(TARGETS tony_arm_direct_slider_panel LIBRARY DESTINATION lib)
find_library(GAZEBO_GUI_LIBRARY gazebo_gui HINTS ${GAZEBO_LIBRARY_DIRS} REQUIRED)
add_library(tony_traffic_gui_sync SHARED src/traffic_test_gui_sync.cpp)
target_compile_features(tony_traffic_gui_sync PRIVATE cxx_std_17)
target_include_directories(tony_traffic_gui_sync PRIVATE ${GAZEBO_INCLUDE_DIRS})
target_link_directories(tony_traffic_gui_sync PRIVATE ${GAZEBO_LIBRARY_DIRS})
ament_target_dependencies(tony_traffic_gui_sync rclcpp gazebo_msgs)
target_link_libraries(tony_traffic_gui_sync ${GAZEBO_LIBRARIES} ${GAZEBO_GUI_LIBRARY} Qt5::Widgets)
install(TARGETS tony_traffic_gui_sync LIBRARY DESTINATION lib)

# Explicit lists keep local archives and unrelated files out of the package.
install(DIRECTORY urdf meshes DESTINATION share/${PROJECT_NAME})
install(DIRECTORY config/moveit DESTINATION share/${PROJECT_NAME}/config)
install(DIRECTORY gazebo/traffic DESTINATION share/${PROJECT_NAME}/gazebo)
install(FILES
  gazebo/course_world.sdf
  gazebo/drive_plugins.sdf
  gazebo/imu_sensor.sdf
  gazebo/laser_sensor.sdf
  gazebo/front_camera.sdf
  DESTINATION share/${PROJECT_NAME}/gazebo)
install(FILES
  config/course_scene.yaml
  config/ekf.yaml
  config/nav2_slam.yaml
  config/slam_toolbox.yaml
  config/traffic.yaml
  config/topological_route.yaml
  config/topological_control.yaml
  config/course_events.yaml
  config/topological_navigation.xml
  DESTINATION share/${PROJECT_NAME}/config)
install(FILES
  launch/gazebo_course.launch.py
  launch/arm_moveit_demo.launch.py
  launch/arm_real_view.launch.py
  launch/arm_real_slider.launch.py
  launch/arm_real_moveit_direct.launch.py
  launch/rviz_collision_compare.launch.py
  launch/slam_navigation.launch.py
  launch/traffic_test.launch.py
  launch/traffic_test_stack.launch.py
  launch/topological_navigation.launch.py
  launch/topological_test.launch.py
  launch/topological_test_stack.launch.py
  DESTINATION share/${PROJECT_NAME}/launch)
install(FILES
  rviz/collision_compare_side_by_side.rviz
  rviz/arm_moveit.rviz
  rviz/slam_navigation.rviz
  rviz/slam_raw_map.rviz
  rviz/traffic_test.rviz
  DESTINATION share/${PROJECT_NAME}/rviz)
install(PROGRAMS
  scripts/plot_arm_voltage.py
  scripts/publish_zero_joint_states.py
  scripts/prepare_real_arm_session.py
  scripts/click_to_nav_goal.py
  scripts/front_marker_detector.py
  scripts/slam_scan_filter.py
  scripts/traffic_supervisor.py
  scripts/traffic_velocity_gate.py
  scripts/traffic_test_scene.py
  scripts/traffic_session_manager.py
  scripts/topological_mission.py
  scripts/course_event_scheduler.py
  scripts/signed_wheel_odometry.py
  DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS
  scripts/simplify_robot_collisions.py
  scripts/generate_traffic_assets.py
  DESTINATION share/${PROJECT_NAME}/scripts)
install(FILES model_manifest.json README.md DESTINATION share/${PROJECT_NAME})
install(FILES Docs/arm_real/README.md DESTINATION share/${PROJECT_NAME}/Docs/arm_real)

ament_package()
