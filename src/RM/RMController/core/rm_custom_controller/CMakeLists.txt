cmake_minimum_required(VERSION 3.8)
project(rm_custom_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

add_compile_options(-std=c++20)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(generate_parameter_library REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(pluginlib REQUIRED)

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

include_directories(
  include
)

generate_parameter_library(rm_custom_controller_parameters
  src/rm_custom_controller.yaml
)

add_library(rm_custom_controller_component SHARED
  src/rm_custom_controller.cpp
)

ament_target_dependencies(rm_custom_controller_component
  rclcpp
  generate_parameter_library
  sensor_msgs
  trajectory_msgs
  std_srvs
  std_msgs
  yaml_cpp_vendor
  rclcpp_components
)

target_link_libraries(rm_custom_controller_component
  rm_custom_controller_parameters
  yaml-cpp
)

add_executable(rm_custom_controller_node
  src/main.cpp
)

target_link_libraries(rm_custom_controller_node
  rm_custom_controller_component
)

rclcpp_components_register_nodes(rm_custom_controller_component "rm_custom_controller::RMCustomController")
pluginlib_export_plugin_description_file(rclcpp_components rm_custom_controller.xml)

install(TARGETS rm_custom_controller_node
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS rm_custom_controller_component
  rm_custom_controller_parameters
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include/
)

install(FILES rm_custom_controller.xml
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY test/
  DESTINATION share/${PROJECT_NAME}/test
)

ament_package()
