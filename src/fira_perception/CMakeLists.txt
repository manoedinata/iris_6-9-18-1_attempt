cmake_minimum_required(VERSION 3.8)
project(fira_perception)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(realsense2pcl src/realsense2pcl.cpp)
target_include_directories(realsense2pcl PRIVATE include)
ament_target_dependencies(
  realsense2pcl geometry_msgs rcl_interfaces rclcpp sensor_msgs tf2 tf2_msgs tf2_ros)
install(TARGETS realsense2pcl DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_depth_to_cloud test/test_depth_to_cloud.cpp)
  target_include_directories(test_depth_to_cloud PRIVATE include)
endif()

ament_package()
