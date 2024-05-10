cmake_minimum_required(VERSION 3.22)
project(humanoid_double_arm)

find_package(ament_cmake REQUIRED)

ament_package()

install(
  DIRECTORY launch urdf meshes
  DESTINATION share/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})