cmake_minimum_required(VERSION 3.8)
project(rm_mit_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(generate_parameter_library REQUIRED)

set(THIS_PACKAGE_DEPENDS
  controller_interface
  geometry_msgs
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
  std_msgs
  std_srvs
  tf2
  tf2_geometry_msgs
  rm_controller_interface
  tf2_msgs
  tf2_ros
  pinocchio
  rm_watch_dog
)

foreach(Dependency IN ITEMS ${THIS_PACKAGE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()

generate_parameter_library(rm_mit_controller_parameters
  src/rm_mit_controller.yaml
)

set(SOURCES
  src/dob.cpp
  src/utile.cpp
  src/callback.cpp
  src/control.cpp
  src/frame.cpp
  src/config.cpp
)

add_library(rm_mit_controller SHARED ${SOURCES})

option(RM_MIT_ENABLE_ASAN "Enable AddressSanitizer for rm_mit_controller" OFF)
option(RM_MIT_ENABLE_TSAN "Enable ThreadSanitizer for rm_mit_controller" OFF)

if(RM_MIT_ENABLE_ASAN AND RM_MIT_ENABLE_TSAN)
  message(FATAL_ERROR "RM_MIT_ENABLE_ASAN and RM_MIT_ENABLE_TSAN cannot be enabled together")
endif()

if(RM_MIT_ENABLE_ASAN OR RM_MIT_ENABLE_TSAN)
  if(NOT (CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang"))
    message(FATAL_ERROR "Sanitizers are only supported with GCC/Clang")
  endif()

  set(RM_MIT_SAN_FLAGS -fno-omit-frame-pointer -g -O1)
  if(RM_MIT_ENABLE_ASAN)
    list(APPEND RM_MIT_SAN_FLAGS -fsanitize=address)
    message(STATUS "rm_mit_controller: AddressSanitizer enabled")
  endif()
  if(RM_MIT_ENABLE_TSAN)
    list(APPEND RM_MIT_SAN_FLAGS -fsanitize=thread)
    message(STATUS "rm_mit_controller: ThreadSanitizer enabled")
  endif()

  target_compile_options(rm_mit_controller PRIVATE ${RM_MIT_SAN_FLAGS})
  target_link_options(rm_mit_controller PRIVATE ${RM_MIT_SAN_FLAGS})
endif()


if(DEBUG)
    target_compile_definitions(rm_mit_controller PRIVATE DEBUG)
    message("Debug mode is ON")
else()
    message("Debug mode is OFF")
endif()

target_compile_features(rm_mit_controller PUBLIC cxx_std_17)
target_include_directories(rm_mit_controller PUBLIC
  "$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>")


target_link_libraries(rm_mit_controller
  rm_mit_controller_parameters
  rm_watch_dog::rm_watch_dog
  pinocchio::pinocchio
)

ament_export_include_directories(
  include
)
ament_export_dependencies(
  ${THIS_PACKAGE_DEPENDS}
)
ament_export_targets(rm_mit_controller HAS_LIBRARY_TARGET)

ament_target_dependencies(rm_mit_controller
  ${THIS_PACKAGE_DEPENDS}
)

pluginlib_export_plugin_description_file(controller_interface rm_mit_controller.xml)

# install

install(DIRECTORY include/
  DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

install(
  TARGETS rm_mit_controller_parameters rm_mit_controller
  EXPORT rm_mit_controller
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
