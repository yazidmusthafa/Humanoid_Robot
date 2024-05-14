cmake_minimum_required(VERSION 3.22)
project(moveit_humanoid_double_arm)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_visual_tools REQUIRED)             #Added##
find_package(moveit_ros_planning_interface REQUIRED)   #Added##

add_executable(box_pick_n_place src/box_pick_n_place.cpp)
ament_target_dependencies(box_pick_n_place moveit_visual_tools moveit_ros_planning_interface rclcpp)

install(TARGETS
  box_pick_n_place
  DESTINATION lib/${PROJECT_NAME}) 

install(
  DIRECTORY launch models meshes config src worlds
  DESTINATION share/${PROJECT_NAME}
  PATTERN "setup_assistant.launch" EXCLUDE)
install(FILES .setup_assistant DESTINATION share/${PROJECT_NAME})

ament_package()