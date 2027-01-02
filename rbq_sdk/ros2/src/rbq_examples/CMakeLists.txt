cmake_minimum_required(VERSION 3.22)
project(rbq_examples)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(Eigen3 REQUIRED)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2 REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(rbq_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rbq_client REQUIRED)

find_package(OpenCV REQUIRED COMPONENTS core imgcodecs)
find_package(cv_bridge REQUIRED)
if(${cv_bridge_VERSION} VERSION_GREATER_EQUAL "3.3.0")
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -DCV_BRDIGE_HAS_HPP")
endif()

add_executable(depth_to_pcl src/depth_to_pcl.cpp)
ament_target_dependencies(depth_to_pcl rclcpp sensor_msgs cv_bridge pcl_conversions pcl_ros OpenCV)

add_executable(rbq_high_level src/rbq_high_level.cpp)
ament_target_dependencies(rbq_high_level rclcpp std_msgs sensor_msgs rbq_msgs)

add_executable(rbq_status_example src/rbq_status_example.cpp)
ament_target_dependencies(rbq_status_example rclcpp std_msgs sensor_msgs rbq_msgs)

add_executable(rbq_target_go src/rbq_target_go.cpp)
ament_target_dependencies(rbq_target_go rclcpp rbq_msgs)

add_executable(rbq_param src/rbq_param.cpp)
ament_target_dependencies(rbq_param rclcpp rcl_interfaces)

# SportClient / ArmClient — the C++ SDK's classes on ROS 2 (package rbq_client)
add_executable(rbq_sport_client src/rbq_sport_client.cpp)
target_compile_features(rbq_sport_client PRIVATE cxx_std_17)
ament_target_dependencies(rbq_sport_client rclcpp std_msgs rbq_client)

add_executable(rbq_arm_cli src/rbq_arm_cli.cpp)
target_compile_features(rbq_arm_cli PRIVATE cxx_std_17)
ament_target_dependencies(rbq_arm_cli rclcpp rbq_client)

install(TARGETS
    depth_to_pcl
    rbq_high_level
    rbq_target_go
    rbq_param
    rbq_sport_client
    rbq_arm_cli
    DESTINATION lib/${PROJECT_NAME}
)

ament_package()
