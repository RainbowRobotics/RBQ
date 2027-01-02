cmake_minimum_required(VERSION 3.8)
project(rbq_client)

# Header only. SportClient.hpp and ArmClient.hpp are the C++ SDK's own files (rbq_sdk/cpp, same clone) — one source for
# C++ and ROS 2, so a change there reaches ROS 2 with no second copy to keep in step. Only the transport,
# include/rbq_sdk/dds/Client.hpp, is this package's (rclcpp instead of bare CycloneDDS). Everything is staged into the
# build folder under the C++ SDK's include names (<rbq_sdk/dds/…>, <rbq_sdk/nlohmann/json.hpp>) and installed from there.

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(api REQUIRED)

set(SDK_INCLUDE "${CMAKE_CURRENT_SOURCE_DIR}/../../../cpp/rbq_sdk_cpp/include")
if(NOT EXISTS "${SDK_INCLUDE}/dds/SportClient.hpp")
  message(FATAL_ERROR "rbq_client needs the C++ SDK headers next to rbq_sdk/ros2 (${SDK_INCLUDE}) — build from a full RBQ clone")
endif()

set(STAGE "${CMAKE_CURRENT_BINARY_DIR}/include")
configure_file(include/rbq_sdk/dds/Client.hpp      "${STAGE}/rbq_sdk/dds/Client.hpp"      COPYONLY)
configure_file("${SDK_INCLUDE}/dds/SportClient.hpp" "${STAGE}/rbq_sdk/dds/SportClient.hpp" COPYONLY)
configure_file("${SDK_INCLUDE}/dds/ArmClient.hpp"   "${STAGE}/rbq_sdk/dds/ArmClient.hpp"   COPYONLY)
configure_file("${SDK_INCLUDE}/nlohmann/json.hpp"   "${STAGE}/rbq_sdk/nlohmann/json.hpp"   COPYONLY)

install(DIRECTORY "${STAGE}/" DESTINATION include/${PROJECT_NAME})

if(BUILD_TESTING)
  # Fake robot service in the same process: answers, timeouts, no-reply, the api map check, GetState parsing.
  add_executable(rbq_client_selftest test/selftest.cpp)
  target_include_directories(rbq_client_selftest PRIVATE "${STAGE}")
  target_compile_features(rbq_client_selftest PRIVATE cxx_std_17)
  ament_target_dependencies(rbq_client_selftest rclcpp api)
  add_test(NAME rbq_client_selftest COMMAND rbq_client_selftest)
endif()

ament_export_include_directories(include/${PROJECT_NAME})
ament_export_dependencies(rclcpp api)
ament_package()
