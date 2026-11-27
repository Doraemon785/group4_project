# Humble does not expose Node2D's neighbor policy through the plugin API.
# Build an isolated copy of the upstream 2D target, with only the course changes.
include(FetchContent)
FetchContent_Declare(course_smac_upstream
  URL https://codeload.github.com/ros2-gbp/navigation2-release/tar.gz/refs/tags/release/humble/nav2_smac_planner/1.1.20-1
  URL_HASH SHA256=768ef6b928bb043d42e3409fd12b7b0b4b037a1fd43700b4c169e5cd8cd57238)
FetchContent_GetProperties(course_smac_upstream)
if(NOT course_smac_upstream_POPULATED)
  FetchContent_Populate(course_smac_upstream)
endif()
set(upstream "${course_smac_upstream_SOURCE_DIR}")
set(patch_file "${CMAKE_CURRENT_SOURCE_DIR}/diagonal.patch")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${patch_file}")
foreach(source node_2d.cpp smoother.cpp)
  configure_file("${upstream}/src/${source}" "${CMAKE_CURRENT_BINARY_DIR}/${source}" COPYONLY)
endforeach()
find_package(Patch REQUIRED)
execute_process(COMMAND "${Patch_EXECUTABLE}" --batch --fuzz=0 -p1 -i "${patch_file}"
  WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}" RESULT_VARIABLE patch_status)
if(NOT patch_status EQUAL 0)
  message(FATAL_ERROR "Cannot apply strict diagonal rules to pinned Smac sources")
endif()
find_package(ompl REQUIRED)
find_package(OpenMP REQUIRED)
add_library(tony_strict_smac SHARED
  ${upstream}/src/smac_planner_2d.cpp ${upstream}/src/a_star.cpp
  ${upstream}/src/collision_checker.cpp ${upstream}/src/analytic_expansion.cpp
  ${upstream}/src/node_hybrid.cpp ${upstream}/src/node_lattice.cpp
  ${upstream}/src/costmap_downsampler.cpp ${upstream}/src/node_basic.cpp
  ${CMAKE_CURRENT_BINARY_DIR}/node_2d.cpp ${CMAKE_CURRENT_BINARY_DIR}/smoother.cpp)
target_compile_features(tony_strict_smac PRIVATE cxx_std_17)
target_compile_definitions(tony_strict_smac PRIVATE nav2_smac_planner=tony_strict_smac)
target_include_directories(tony_strict_smac PRIVATE "${upstream}/include" ${OMPL_INCLUDE_DIRS})
target_link_libraries(tony_strict_smac Eigen3::Eigen ${OMPL_LIBRARIES} OpenMP::OpenMP_CXX)
ament_target_dependencies(tony_strict_smac nav2_core nav2_costmap_2d nav2_util pluginlib angles)
install(TARGETS tony_strict_smac LIBRARY DESTINATION lib)
