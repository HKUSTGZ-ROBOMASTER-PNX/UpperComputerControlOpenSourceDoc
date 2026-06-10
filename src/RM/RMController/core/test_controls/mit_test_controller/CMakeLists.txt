cmake_minimum_required(VERSION 3.8)
project(mit_test_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(THIS_PACKAGE_INCLUDE_DEPENDS
  controller_interface
  ament_cmake
  hardware_interface
  generate_parameter_library
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
  std_srvs
  tf2
  tf2_geometry_msgs
  rm_controller_interface
  tf2_msgs
  pinocchio
  rm_watch_dog
)

foreach(Dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()

generate_parameter_library(mit_test_controller_parameters
  src/mit_test_controller.yaml
)

file(GLOB_RECURSE SOURCES "src/*.cpp")

add_library(mit_test_controller SHARED ${SOURCES})


if(DEBUG)
    target_compile_definitions(mit_test_controller PRIVATE DEBUG)
    message("Debug mode is ON")
else()
    message("Debug mode is OFF")
endif()

target_include_directories(mit_test_controller
  PUBLIC
  include
)

target_compile_features(mit_test_controller PUBLIC cxx_std_17)
target_include_directories(mit_test_controller PUBLIC
  "$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")


target_link_libraries(mit_test_controller
  mit_test_controller_parameters
  rm_watch_dog::rm_watch_dog
  pinocchio::pinocchio
)

ament_export_include_directories(
  include
)

ament_target_dependencies(mit_test_controller
  ${THIS_PACKAGE_INCLUDE_DEPENDS}
)

pluginlib_export_plugin_description_file(controller_interface mit_test_controller.xml)

# install

install(DIRECTORY include DESTINATION share/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

install(
  TARGETS mit_test_controller_parameters mit_test_controller
  EXPORT mit_test_controller
  RUNTIME DESTINATION bin
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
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
