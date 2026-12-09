cmake_minimum_required(VERSION 3.8)
project(search)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(navigation REQUIRED)

add_executable(warehouse_route src/warehouse_route.cpp)
add_executable(depth_tracker src/depth_tracker.cpp)

ament_target_dependencies(warehouse_route
  rclcpp
  rclcpp_action
  geometry_msgs
  nav_msgs
  nav2_msgs
  sensor_msgs
  vision_msgs
  visualization_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  navigation
)

# The professor's navigation package exports the navigator library target.
if(TARGET navigator)
  target_link_libraries(warehouse_route navigator)
elseif(TARGET navigation::navigator)
  target_link_libraries(warehouse_route navigation::navigator)
endif()

ament_target_dependencies(depth_tracker
  rclcpp
  geometry_msgs
  sensor_msgs
  vision_msgs
  visualization_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

install(TARGETS warehouse_route depth_tracker DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
