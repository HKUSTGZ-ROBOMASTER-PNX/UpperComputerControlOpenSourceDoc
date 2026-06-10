cmake_minimum_required(VERSION 3.22)
project(rm_position_speed_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# C++20
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# find dependencies
set(THIS_PACKAGE_INCLUDE_DEPENDS
  controller_interface
  hardware_interface
  generate_parameter_library
  nav_msgs
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
  std_srvs
  tf2
  tf2_geometry_msgs
  rm_controller_interface
  tf2_msgs
  rm_pid_controller
  rm_watch_dog
)

option(DEBUG "启动debug发布者" ON)

find_package(ament_cmake REQUIRED)
find_package(backward_ros REQUIRED)
find_package(Eigen3 CONFIG REQUIRED)

foreach(Dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()


generate_parameter_library(rm_position_speed_controller_parameters
  src/rm_position_speed_controller.yaml
)

file(GLOB_RECURSE SOURCES "src/*.cpp")

message(${SOURCES})

add_library(rm_position_speed_controller SHARED ${SOURCES})

if(DEBUG)
    target_compile_definitions(rm_position_speed_controller PRIVATE DEBUG)
    message("Debug mode is ON")
else()
    message("Debug mode is OFF")
endif()

target_include_directories(rm_position_speed_controller
  PUBLIC
  include
)

target_compile_features(rm_position_speed_controller PUBLIC cxx_std_17)
target_include_directories(rm_position_speed_controller PUBLIC
  "$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")
target_link_libraries(rm_position_speed_controller
  rm_position_speed_controller_parameters
  rm_pid_controller::rm_pid_controller
  rm_watch_dog::rm_watch_dog
)

ament_target_dependencies(rm_position_speed_controller
  ${THIS_PACKAGE_INCLUDE_DEPENDS}
)

target_link_libraries(rm_position_speed_controller Eigen3::Eigen)


ament_export_include_directories(
  include
)

pluginlib_export_plugin_description_file(controller_interface rm_position_speed_controller.xml)

install(
  TARGETS rm_position_speed_controller_parameters rm_position_speed_controller
  EXPORT rm_position_speed_controller
  RUNTIME DESTINATION bin
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
)

install(
  DIRECTORY test/
  DESTINATION share/${PROJECT_NAME}/test
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
