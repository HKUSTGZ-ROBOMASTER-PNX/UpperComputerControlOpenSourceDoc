cmake_minimum_required(VERSION 3.22)
project(rm_lead_screw_gripper_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# C++20
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Find dependencies
set(THIS_PACKAGE_INCLUDE_DEPENDS
  controller_interface
  hardware_interface
  generate_parameter_library
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
  std_srvs
  rm_watch_dog
)

find_package(ament_cmake REQUIRED)

foreach(Dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()

# Generate parameter library
generate_parameter_library(
  rm_lead_screw_gripper_controller_parameters
  src/rm_lead_screw_gripper_controller.yaml
)

# Compile all source files
file(GLOB_RECURSE SOURCES "src/*.cpp")

add_library(rm_lead_screw_gripper_controller SHARED ${SOURCES})

target_include_directories(rm_lead_screw_gripper_controller
  PUBLIC
  include
)

target_compile_features(rm_lead_screw_gripper_controller PUBLIC cxx_std_20)

target_include_directories(rm_lead_screw_gripper_controller PUBLIC
  "$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")

target_link_libraries(rm_lead_screw_gripper_controller
  rm_lead_screw_gripper_controller_parameters
  rm_watch_dog::rm_watch_dog
)

ament_target_dependencies(rm_lead_screw_gripper_controller
  ${THIS_PACKAGE_INCLUDE_DEPENDS}
)

ament_export_include_directories(
  include
)

pluginlib_export_plugin_description_file(
  controller_interface
  rm_lead_screw_gripper_controller.xml
)

install(
  TARGETS rm_lead_screw_gripper_controller_parameters rm_lead_screw_gripper_controller
  EXPORT rm_lead_screw_gripper_controller
  RUNTIME DESTINATION bin
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
)

install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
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
