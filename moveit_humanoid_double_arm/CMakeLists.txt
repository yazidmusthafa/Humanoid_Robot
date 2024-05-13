cmake_minimum_required(VERSION 3.22)
project(moveit_humanoid_double_arm)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)

ament_package()

install(
  DIRECTORY launch models meshes config
  DESTINATION share/${PROJECT_NAME}
  PATTERN "setup_assistant.launch" EXCLUDE)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES .setup_assistant DESTINATION share/${PROJECT_NAME})
