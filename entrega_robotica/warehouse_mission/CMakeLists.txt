cmake_minimum_required(VERSION 3.8)
project(warehouse_mission)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED)
find_package(nlohmann_json REQUIRED)

add_executable(mission_bt src/mission_bt.cpp)
ament_target_dependencies(mission_bt
  rclcpp rclcpp_action std_msgs std_srvs nav2_msgs lifecycle_msgs nav_msgs tf2 tf2_ros ament_index_cpp behaviortree_cpp_v3)
target_link_libraries(mission_bt nlohmann_json::nlohmann_json)

install(TARGETS mission_bt DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY behavior_trees launch DESTINATION share/${PROJECT_NAME})

ament_package()
