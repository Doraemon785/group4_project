# The Jammy libgazebo binds its Master methods internally. Build its original
# four-source library, using the distro transport, physics and sensor libraries.
include(FetchContent)
FetchContent_Declare(course_gazebo_classic
  URL https://codeload.github.com/gazebosim/gazebo-classic/tar.gz/refs/tags/gazebo11_11.10.2
  URL_HASH SHA256=51976f29e375463e3bbf1343b7532b038728f13389e94e78b2fa8271911b2dcb)
FetchContent_GetProperties(course_gazebo_classic)
if(NOT course_gazebo_classic_POPULATED)
  FetchContent_Populate(course_gazebo_classic)
endif()
set(upstream "${course_gazebo_classic_SOURCE_DIR}/gazebo")
configure_file("${upstream}/Master.cc" "${CMAKE_CURRENT_BINARY_DIR}/Master.cc" COPYONLY)
set(patch_file "${CMAKE_CURRENT_SOURCE_DIR}/late_read.patch")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${patch_file}")
find_package(Patch REQUIRED)
execute_process(COMMAND "${Patch_EXECUTABLE}" --batch --fuzz=0 -p1 -i "${patch_file}"
  WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}" RESULT_VARIABLE patch_status)
if(NOT patch_status EQUAL 0)
  message(FATAL_ERROR "Cannot apply Gazebo Master connection-lifetime fix")
endif()
add_library(course_gazebo_master SHARED "${CMAKE_CURRENT_BINARY_DIR}/Master.cc"
  "${upstream}/Server.cc" "${upstream}/gazebo.cc" "${upstream}/gazebo_shared.cc")
target_compile_features(course_gazebo_master PRIVATE cxx_std_17)
target_include_directories(course_gazebo_master PRIVATE "${upstream}" "${course_gazebo_classic_SOURCE_DIR}" ${GAZEBO_INCLUDE_DIRS})
target_link_directories(course_gazebo_master PRIVATE ${GAZEBO_LIBRARY_DIRS})
# Exclude the original libgazebo itself to avoid linking the replacement to itself.
set(dependencies ${GAZEBO_LIBRARIES})
list(FILTER dependencies EXCLUDE REGEX "(^gazebo$|/libgazebo\\.so(\\..*)?$)")
target_link_libraries(course_gazebo_master PRIVATE ${dependencies})
set_target_properties(course_gazebo_master PROPERTIES OUTPUT_NAME gazebo SOVERSION 11)
install(TARGETS course_gazebo_master LIBRARY DESTINATION lib/${PROJECT_NAME}/gazebo_classic)

if(BUILD_TESTING)
  find_package(TBB REQUIRED)
  add_executable(course_gazebo_disconnect_check "${PROJECT_SOURCE_DIR}/tests/gazebo_disconnect_check.cpp")
  # Drive the private callbacks in a fixed order without relying on OS scheduling.
  target_compile_options(course_gazebo_disconnect_check PRIVATE -fno-access-control)
  target_include_directories(course_gazebo_disconnect_check PRIVATE ${GAZEBO_INCLUDE_DIRS})
  target_link_libraries(course_gazebo_disconnect_check PRIVATE course_gazebo_master TBB::tbb ${dependencies})
  add_test(NAME gazebo_late_read COMMAND course_gazebo_disconnect_check read)
  add_test(NAME gazebo_queued_disconnect COMMAND course_gazebo_disconnect_check queued)
endif()
