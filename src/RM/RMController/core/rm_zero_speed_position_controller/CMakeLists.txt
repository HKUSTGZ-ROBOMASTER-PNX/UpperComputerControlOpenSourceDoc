cmake_minimum_required(VERSION 3.22)
project(rm_zero_speed_position_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# C++17
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# find dependencies
set(THIS_PACKAGE_INCLUDE_DEPENDS
  controller_interface
  hardware_interface
  generate_parameter_library
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
  std_msgs
  rm_controller_interface
  rm_watch_dog
)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 CONFIG REQUIRED)

foreach(Dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()

generate_parameter_library(rm_zero_speed_position_controller_parameters
  src/rm_zero_speed_position_controller.yaml
)

file(GLOB_RECURSE SOURCES "src/*.cpp")

add_library(rm_zero_speed_position_controller SHARED ${SOURCES})

target_include_directories(rm_zero_speed_position_controller
  PUBLIC
  include
)

target_compile_features(rm_zero_speed_position_controller PUBLIC cxx_std_17)
target_include_directories(rm_zero_speed_position_controller PUBLIC
  "$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")
target_link_libraries(rm_zero_speed_position_controller
  rm_zero_speed_position_controller_parameters
  rm_watch_dog::rm_watch_dog
)

ament_target_dependencies(rm_zero_speed_position_controller
  ${THIS_PACKAGE_INCLUDE_DEPENDS}
)

target_link_libraries(rm_zero_speed_position_controller Eigen3::Eigen)

ament_export_include_directories(
  include
)

pluginlib_export_plugin_description_file(controller_interface rm_zero_speed_position_controller.xml)

install(
  TARGETS rm_zero_speed_position_controller_parameters rm_zero_speed_position_controller
  EXPORT rm_zero_speed_position_controller
  RUNTIME DESTINATION bin
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
)

install(
  DIRECTORY test/
  DESTINATION share/${PROJECT_NAME}/test
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  ament_add_gtest(test_rm_zero_speed_pid
    test/test_pid.cpp
    src/rm_zero_speed_pid.cpp
  )
  if(TARGET test_rm_zero_speed_pid)
    target_include_directories(test_rm_zero_speed_pid PRIVATE include)
  endif()

  ament_add_gtest(test_rm_zero_speed_controller
    test/test_controller.cpp
    src/rm_zero_speed_pid.cpp
  )
  if(TARGET test_rm_zero_speed_controller)
    target_include_directories(test_rm_zero_speed_controller PRIVATE include)
  endif()
endif()

ament_package()
