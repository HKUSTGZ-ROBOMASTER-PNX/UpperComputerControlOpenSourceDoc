cmake_minimum_required(VERSION 3.22)
project(rm_speed_effor_controller)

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
  tf2_msgs
  dynamic_pid_controller
  rm_watch_dog
)

option(DEBUG "启动debug发布者" ON)

find_package(ament_cmake REQUIRED)
find_package(backward_ros REQUIRED)
find_package(Eigen3 CONFIG REQUIRED)

foreach(Dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

generate_parameter_library(rm_speed_effor_controller_parameters
  src/rm_speed_effor_controller.yaml
)

file(GLOB_RECURSE SOURCES "src/*.cpp")

message(${SOURCES})

add_library(rm_speed_effor_controller SHARED ${SOURCES})

target_include_directories(rm_speed_effor_controller
  PUBLIC
  include
)
target_compile_features(rm_speed_effor_controller PUBLIC cxx_std_17)
target_include_directories(rm_speed_effor_controller PUBLIC
  "$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")
target_link_libraries(rm_speed_effor_controller
  rm_speed_effor_controller_parameters
  dynamic_pid_controller::dynamic_pid_controller
  rm_watch_dog::rm_watch_dog
)

ament_target_dependencies(rm_speed_effor_controller
  ${THIS_PACKAGE_INCLUDE_DEPENDS}
)

target_link_libraries(rm_speed_effor_controller Eigen3::Eigen)


ament_export_include_directories(
  include
)

pluginlib_export_plugin_description_file(controller_interface rm_speed_effor_controller.xml)

install(
  TARGETS rm_speed_effor_controller_parameters rm_speed_effor_controller
  EXPORT rm_speed_effor_controller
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
