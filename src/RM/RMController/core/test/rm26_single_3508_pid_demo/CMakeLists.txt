cmake_minimum_required(VERSION 3.22)
project(rm26_single_3508_pid_demo)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
