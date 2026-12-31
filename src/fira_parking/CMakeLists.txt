cmake_minimum_required(VERSION 3.8)
project(fira_parking)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(hdbscan_cpp REQUIRED)
find_package(nlohmann_json 3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)

add_executable(wasd_teleop src/wasd_teleop.cpp)
target_include_directories(wasd_teleop PRIVATE include)
ament_target_dependencies(wasd_teleop rclcpp std_msgs)
target_link_libraries(wasd_teleop nlohmann_json::nlohmann_json)
install(TARGETS wasd_teleop DESTINATION lib/${PROJECT_NAME})
add_executable(pcl_clustering src/pcl_clustering.cpp)
target_include_directories(pcl_clustering PRIVATE include)
ament_target_dependencies(
  pcl_clustering geometry_msgs hdbscan_cpp rclcpp sensor_msgs tf2 tf2_msgs tf2_ros
  visualization_msgs)
install(TARGETS pcl_clustering DESTINATION lib/${PROJECT_NAME})

add_executable(parking_spot_detection src/parking_spot_detection.cpp)
target_include_directories(parking_spot_detection PRIVATE include)
ament_target_dependencies(
  parking_spot_detection geometry_msgs rclcpp sensor_msgs visualization_msgs)
install(TARGETS parking_spot_detection DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch rviz DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_keys test/test_keys.cpp)
  target_include_directories(test_keys PRIVATE include)
  ament_add_gtest(test_clustering test/test_clustering.cpp)
  target_include_directories(test_clustering PRIVATE include)
  ament_target_dependencies(test_clustering hdbscan_cpp)
  ament_add_gtest(test_parking_spot test/test_parking_spot.cpp)
  target_include_directories(test_parking_spot PRIVATE include)
endif()

ament_package()
