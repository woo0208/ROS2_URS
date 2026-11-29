cmake_minimum_required(VERSION 3.16)
project(ultrasonic_radar LANGUAGES CXX)

set(REPOSITORY_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../..")
set(PROTOCOL_DIR "${REPOSITORY_ROOT}/firmware/radar_app/sketch")
set(TEST_DIR "${REPOSITORY_ROOT}/tests")
set(LOCAL_TESTS_DEFAULT OFF)
if(EXISTS "${TEST_DIR}/CMakeLists.txt")
  set(LOCAL_TESTS_DEFAULT ON)
endif()
option(BUILD_TESTING "Build the local radar tests" ${LOCAL_TESTS_DEFAULT})

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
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
install(TARGETS radar_node DESTINATION lib/${PROJECT_NAME})

include(CTest)
if(BUILD_TESTING)
  if(NOT EXISTS "${TEST_DIR}/CMakeLists.txt")
    message(FATAL_ERROR "BUILD_TESTING requires the local tests directory")
  endif()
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
  set_tests_properties(radar_mock_pipeline PROPERTIES TIMEOUT 45)
endif()

ament_package()
