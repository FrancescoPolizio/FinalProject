cmake_minimum_required(VERSION 3.8)
project(dev)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED) 
find_package(moveit_ros_planning_interface REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)      
find_package(gazebo_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)     
find_package(neo_simulation2 REQUIRED)

add_executable(pick_place_node src/pick_and_place_node.cpp)
ament_target_dependencies(pick_place_node
  rclcpp
  moveit_ros_planning_interface
  geometry_msgs
  tf2_geometry_msgs
  std_msgs
  shape_msgs
  moveit_msgs
)


add_executable(environment_server src/env_server.cpp)
ament_target_dependencies(environment_server 
    rclcpp 
    std_msgs 
    std_srvs 
    gazebo_msgs
)

add_executable(mobile_mission src/mobile_mission.cpp)
ament_target_dependencies(mobile_mission
    rclcpp
    rclcpp_action
    nav2_msgs
    geometry_msgs
    std_msgs
    std_srvs
)

install(TARGETS
  pick_place_node
  environment_server
  mobile_mission
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  world
  config 
  urdf
  rviz
  maps
  DESTINATION share/${PROJECT_NAME}
)

ament_package()