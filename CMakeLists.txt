cmake_minimum_required(VERSION 3.8)
project(tony_slam)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(tony_slam_traffic)
ament_python_install_package(tony_slam_arm)
option(TONY_ONBOARD "Build the headless hardware course without the GUI or simulator" OFF)
find_package(rclcpp REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
if(NOT TONY_ONBOARD)
  find_package(gazebo_ros REQUIRED)
  find_package(gazebo_plugins REQUIRED)
  find_package(gazebo REQUIRED)
  find_package(robot_localization REQUIRED)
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
endif()
find_package(gazebo_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED)
add_library(tony_topology_bt SHARED src/topology_bt.cpp)
target_compile_features(tony_topology_bt PRIVATE cxx_std_17)
target_compile_definitions(tony_topology_bt PRIVATE BT_PLUGIN_EXPORT)
ament_target_dependencies(tony_topology_bt rclcpp std_msgs behaviortree_cpp_v3)
install(TARGETS tony_topology_bt LIBRARY DESTINATION lib)
find_package(nav2_behavior_tree REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(rclcpp_action REQUIRED)
add_library(tony_course_requests_bt SHARED src/course_navigation_requests.cpp)
target_compile_features(tony_course_requests_bt PRIVATE cxx_std_17)
target_compile_definitions(tony_course_requests_bt PRIVATE BT_PLUGIN_EXPORT)
ament_target_dependencies(tony_course_requests_bt behaviortree_cpp_v3 nav2_behavior_tree
  nav2_util nav2_msgs nav_msgs rclcpp rclcpp_action nav2_costmap_2d tf2_ros)
install(TARGETS tony_course_requests_bt LIBRARY DESTINATION lib)
# Nav2 resolves its BT plugins by library name through the package environment.
ament_environment_hooks("${ament_cmake_package_templates_ENVIRONMENT_HOOK_LIBRARY_PATH}")
find_package(pluginlib REQUIRED)
find_package(nav2_core REQUIRED)
add_subdirectory(cmake/strict_smac)
option(TONY_REAL_ONLY "Skip standalone Gazebo master build for hardware" OFF)
if(NOT TONY_ONBOARD AND NOT TONY_REAL_ONLY AND gazebo_VERSION VERSION_EQUAL "11.10.2")
  add_subdirectory(cmake/gazebo_master)
endif()
pluginlib_export_plugin_description_file(nav2_core strict_smac_plugin.xml)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)
add_library(tony_envelope_clearance SHARED
  src/envelope_clearance_layer.cpp src/scoped_obstacle_layer.cpp)
ament_target_dependencies(tony_envelope_clearance nav2_costmap_2d pluginlib)
target_include_directories(tony_envelope_clearance PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(tony_envelope_clearance ${OpenCV_LIBS})
pluginlib_export_plugin_description_file(nav2_costmap_2d course_costmap_plugins.xml)
install(TARGETS tony_envelope_clearance LIBRARY DESTINATION lib)
add_library(tony_course_progress SHARED src/course_progress_checker.cpp)
ament_target_dependencies(tony_course_progress nav2_core pluginlib)
pluginlib_export_plugin_description_file(nav2_core course_nav_plugins.xml)
install(TARGETS tony_course_progress LIBRARY DESTINATION lib)
find_package(nav2_regulated_pure_pursuit_controller REQUIRED)
add_library(tony_course_tracking SHARED src/course_tracking_controller.cpp)
ament_target_dependencies(tony_course_tracking nav2_regulated_pure_pursuit_controller
  nav2_core nav2_costmap_2d rclcpp tf2_ros pluginlib std_msgs)
pluginlib_export_plugin_description_file(nav2_core course_tracking_plugins.xml)
install(TARGETS tony_course_tracking LIBRARY DESTINATION lib)
find_package(moveit_ros_move_group REQUIRED)
if(NOT TONY_ONBOARD)
  find_package(Qt5 REQUIRED COMPONENTS Widgets)
  find_package(rviz_common REQUIRED)
  find_package(rviz_default_plugins REQUIRED)
  find_package(rviz_rendering REQUIRED)
  find_package(moveit_ros_visualization REQUIRED)
  add_library(tony_course_motion_planning SHARED src/course_motion_planning_display.cpp)
  target_compile_features(tony_course_motion_planning PRIVATE cxx_std_17)
  ament_target_dependencies(tony_course_motion_planning rviz_common pluginlib)
  target_link_libraries(tony_course_motion_planning Qt5::Widgets
    moveit_ros_visualization::moveit_motion_planning_rviz_plugin_core)
  pluginlib_export_plugin_description_file(rviz_common course_motion_planning_plugins.xml)
  install(TARGETS tony_course_motion_planning LIBRARY DESTINATION lib)
endif()
find_package(tf2_eigen REQUIRED)
add_library(tony_pick_preview SHARED src/pick_path_preview.cpp)
target_compile_features(tony_pick_preview PRIVATE cxx_std_17)
ament_target_dependencies(tony_pick_preview moveit_ros_move_group pluginlib tf2_eigen)
pluginlib_export_plugin_description_file(moveit_ros_move_group pick_preview_plugin.xml)
install(TARGETS tony_pick_preview LIBRARY DESTINATION lib)

if(NOT TONY_ONBOARD)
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
  add_library(tony_traffic_test_panel SHARED src/traffic_test_panel.cpp)
  target_compile_features(tony_traffic_test_panel PRIVATE cxx_std_17)
  ament_target_dependencies(tony_traffic_test_panel rviz_common rviz_default_plugins
    rviz_rendering pluginlib rclcpp std_msgs std_srvs)
  target_link_libraries(tony_traffic_test_panel Qt5::Widgets)
  pluginlib_export_plugin_description_file(rviz_common traffic_plugins.xml)
  install(TARGETS tony_traffic_test_panel LIBRARY DESTINATION lib)
  find_package(rcl_interfaces REQUIRED)
  find_package(interbotix_xs_msgs QUIET)
  if(interbotix_xs_msgs_FOUND)
    add_library(tony_arm_direct_slider_panel SHARED src/arm_direct_slider_panel.cpp)
    target_compile_features(tony_arm_direct_slider_panel PRIVATE cxx_std_17)
    ament_target_dependencies(tony_arm_direct_slider_panel rviz_common pluginlib rclcpp
      rcl_interfaces sensor_msgs std_msgs std_srvs interbotix_xs_msgs)
    target_link_libraries(tony_arm_direct_slider_panel Qt5::Widgets)
    pluginlib_export_plugin_description_file(rviz_common arm_direct_slider_plugins.xml)
    install(TARGETS tony_arm_direct_slider_panel LIBRARY DESTINATION lib)
  endif()
  add_library(tony_arm_real_panel SHARED src/arm_real_panel.cpp)
  target_compile_features(tony_arm_real_panel PRIVATE cxx_std_17)
  ament_target_dependencies(tony_arm_real_panel rviz_common pluginlib rclcpp std_msgs std_srvs)
  target_link_libraries(tony_arm_real_panel Qt5::Widgets)
  pluginlib_export_plugin_description_file(rviz_common arm_real_plugins.xml)
  install(TARGETS tony_arm_real_panel LIBRARY DESTINATION lib)
  find_library(GAZEBO_GUI_LIBRARY gazebo_gui HINTS ${GAZEBO_LIBRARY_DIRS} REQUIRED)
  add_library(tony_traffic_gui_sync SHARED src/traffic_test_gui_sync.cpp)
  target_compile_features(tony_traffic_gui_sync PRIVATE cxx_std_17)
  target_include_directories(tony_traffic_gui_sync PRIVATE ${GAZEBO_INCLUDE_DIRS})
  target_link_directories(tony_traffic_gui_sync PRIVATE ${GAZEBO_LIBRARY_DIRS})
  ament_target_dependencies(tony_traffic_gui_sync rclcpp gazebo_msgs)
  target_link_libraries(tony_traffic_gui_sync ${GAZEBO_LIBRARIES} ${GAZEBO_GUI_LIBRARY} Qt5::Widgets)
  install(TARGETS tony_traffic_gui_sync LIBRARY DESTINATION lib)
endif()

# Explicit lists keep local archives and unrelated files out of the package.
install(FILES maps/real_field.yaml maps/real_field.pgm maps/real_field_landmarks.yaml
  DESTINATION share/${PROJECT_NAME}/maps)
install(DIRECTORY urdf meshes DESTINATION share/${PROJECT_NAME})
install(DIRECTORY config/moveit config/field DESTINATION share/${PROJECT_NAME}/config)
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
  config/field_scene.yaml
  config/field_task.yaml
  config/pick_demo.yaml
  config/full_course.yaml
  config/ekf.yaml
  config/nav2_slam.yaml
  config/slam_toolbox.yaml
  config/traffic.yaml
  config/topological_route.yaml
  config/field_topological_route.yaml
  config/topological_control.yaml
  config/course_events.yaml
  config/topological_navigation.xml
  DESTINATION share/${PROJECT_NAME}/config)
install(FILES
  launch/gazebo_course.launch.py
  launch/course_camera_debug.launch.py
  launch/arm_moveit_demo.launch.py
  launch/arm_real_view.launch.py
  launch/arm_real_slider.launch.py
  launch/arm_real_moveit_direct.launch.py
  launch/gazebo_pick_demo.launch.py
  launch/real_course_view.launch.py
  launch/full_course.launch.py
  launch/full_course_test.launch.py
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
  rviz/real_field.rviz
  rviz/slam_raw_map.rviz
  rviz/traffic_test.rviz
  DESTINATION share/${PROJECT_NAME}/rviz)
install(PROGRAMS
  scripts/publish_zero_joint_states.py
  scripts/arm_sparse_jtc.py
  scripts/plot_arm_voltage.py
  scripts/robot_lidar_panel.py
  scripts/prepare_real_arm_session.py
  scripts/gazebo_pick_task.py
  scripts/course_robot_state.py
  scripts/course_rgbd.py
  scripts/course_controller_startup.py
  scripts/course_localization_startup.py
  scripts/course_gimbal.py
  scripts/course_native_drive.py
  scripts/measure_base_turn.py
  scripts/course_camera_debug.py
  scripts/course_camera_transport.py
  scripts/course_manipulation.py
  scripts/full_course_mission.py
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

if(BUILD_TESTING)
  enable_testing()
  add_executable(course_tracking_tf_check tests/course_tracking_tf_check.cpp)
  ament_target_dependencies(course_tracking_tf_check nav2_core rclcpp tf2_ros geometry_msgs)
  add_test(NAME course_tracking_tf COMMAND course_tracking_tf_check)
  add_executable(course_center_grid_check tests/course_center_grid_check.cpp)
  ament_target_dependencies(course_center_grid_check nav2_core nav2_costmap_2d pluginlib)
  add_test(NAME course_center_grid COMMAND course_center_grid_check)
  set_tests_properties(course_center_grid PROPERTIES TIMEOUT 35
    ENVIRONMENT "ROS_DOMAIN_ID=193;ROS_LOCALHOST_ONLY=1")
  add_executable(course_navigation_requests_check tests/course_navigation_requests_check.cpp)
  target_compile_features(course_navigation_requests_check PRIVATE cxx_std_17)
  ament_target_dependencies(course_navigation_requests_check behaviortree_cpp_v3 nav2_behavior_tree
    nav2_util nav2_msgs nav_msgs rclcpp rclcpp_action)
  add_test(NAME course_navigation_requests
    COMMAND course_navigation_requests_check $<TARGET_FILE:tony_course_requests_bt>)
  set_tests_properties(course_navigation_requests PROPERTIES TIMEOUT 65
    ENVIRONMENT "ROS_DOMAIN_ID=191;ROS_LOCALHOST_ONLY=1")
endif()

ament_package()
