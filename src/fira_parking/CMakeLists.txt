cmake_minimum_required(VERSION 3.8)
project(fira_parking)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(hdbscan_cpp REQUIRED)
find_package(nlohmann_json 3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(wasd_teleop src/wasd_teleop.cpp)
target_include_directories(wasd_teleop PRIVATE include)
ament_target_dependencies(wasd_teleop rclcpp std_msgs)
target_link_libraries(wasd_teleop nlohmann_json::nlohmann_json)
install(TARGETS wasd_teleop DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch rviz DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_keys test/test_keys.cpp)
  target_include_directories(test_keys PRIVATE include)
endif()

ament_package()
