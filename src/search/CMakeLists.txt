cmake_minimum_required(VERSION 3.8)
project(search)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

add_executable(search_node src/search_node.cpp)

ament_target_dependencies(search_node
  rclcpp
  geometry_msgs
  nav_msgs
)

install(TARGETS search_node DESTINATION lib/${PROJECT_NAME})

ament_package()
