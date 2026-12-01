cmake_minimum_required(VERSION 3.16)
project(ultrasonic_radar LANGUAGES CXX)

set(REPOSITORY_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../..")
set(PROTOCOL_DIR "${REPOSITORY_ROOT}/firmware/radar_app/sketch")
set(TEST_DIR "${REPOSITORY_ROOT}/tests")
option(BUILD_TESTING "Build the radar tests" OFF)

find_package(ament_cmake REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)
find_path(MSGPACK_INCLUDE_DIR msgpack.hpp REQUIRED)

add_library(radar_core STATIC src/scan_data.cpp src/router_client.cpp)
target_compile_features(radar_core PUBLIC cxx_std_17)
target_compile_options(radar_core PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(radar_core PUBLIC src "${PROTOCOL_DIR}")
target_include_directories(radar_core SYSTEM PUBLIC "${MSGPACK_INCLUDE_DIR}")

add_executable(radar_node src/radar_node.cpp)
target_compile_options(radar_node PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(radar_node radar_core)
ament_target_dependencies(radar_node geometry_msgs rclcpp sensor_msgs tf2_ros)

add_library(obstacle_analysis STATIC src/obstacle_analysis.cpp)
target_compile_features(obstacle_analysis PUBLIC cxx_std_17)
target_compile_options(obstacle_analysis PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(obstacle_analysis PUBLIC src)

add_executable(obstacle_monitor src/obstacle_monitor.cpp)
target_compile_options(obstacle_monitor PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(obstacle_monitor obstacle_analysis)
ament_target_dependencies(obstacle_monitor
  diagnostic_msgs geometry_msgs rcl_interfaces rclcpp sensor_msgs std_msgs visualization_msgs)
install(TARGETS radar_node obstacle_monitor DESTINATION lib/${PROJECT_NAME})

include(CTest)
if(BUILD_TESTING)
  find_package(laser_geometry REQUIRED)
  add_executable(test_scan "${TEST_DIR}/test_scan.cpp")
  target_link_libraries(test_scan PRIVATE radar_core)
  add_test(NAME radar_unit COMMAND test_scan)

  add_executable(fake_router "${TEST_DIR}/fake_router.cpp")
  target_link_libraries(fake_router PRIVATE radar_core)

  add_executable(check_scan "${TEST_DIR}/check_scan.cpp")
  target_link_libraries(check_scan radar_core)
  ament_target_dependencies(check_scan rclcpp sensor_msgs laser_geometry)
  add_test(NAME radar_mock_pipeline
    COMMAND bash "${TEST_DIR}/test_pipeline.sh"
      "$<TARGET_FILE:radar_node>" "$<TARGET_FILE:check_scan>" "$<TARGET_FILE:fake_router>")

  add_executable(test_obstacle_analysis "${TEST_DIR}/test_obstacle_analysis.cpp")
  target_link_libraries(test_obstacle_analysis PRIVATE obstacle_analysis)
  add_test(NAME obstacle_analysis_unit COMMAND test_obstacle_analysis)

  add_executable(check_obstacles "${TEST_DIR}/check_obstacles.cpp")
  ament_target_dependencies(check_obstacles
    diagnostic_msgs rclcpp sensor_msgs tf2_ros visualization_msgs)
  add_test(NAME obstacle_mock_pipeline
    COMMAND bash "${TEST_DIR}/test_obstacles.sh" "$<TARGET_FILE:radar_node>"
      "$<TARGET_FILE:obstacle_monitor>" "$<TARGET_FILE:check_obstacles>")
  set_tests_properties(radar_mock_pipeline obstacle_mock_pipeline PROPERTIES TIMEOUT 50 RUN_SERIAL TRUE)
endif()

ament_package()
