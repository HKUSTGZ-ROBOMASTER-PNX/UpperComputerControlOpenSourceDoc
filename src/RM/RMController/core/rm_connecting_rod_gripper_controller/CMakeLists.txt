cmake_minimum_required(VERSION 3.22)
project(rm_connecting_rod_gripper_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(THIS_PACKAGE_INCLUDE_DEPENDS
  controller_interface
  generate_parameter_library
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
  std_msgs
)

find_package(ament_cmake REQUIRED)

foreach(Dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()

generate_parameter_library(
  rm_connecting_rod_gripper_controller_parameters
  src/rm_connecting_rod_gripper_controller.yaml
)

file(GLOB_RECURSE SOURCES "src/*.cpp")

add_library(rm_connecting_rod_gripper_controller SHARED ${SOURCES})

target_compile_features(rm_connecting_rod_gripper_controller PUBLIC cxx_std_20)
target_include_directories(rm_connecting_rod_gripper_controller PUBLIC
  "$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
)
target_link_libraries(rm_connecting_rod_gripper_controller
  rm_connecting_rod_gripper_controller_parameters
)
ament_target_dependencies(rm_connecting_rod_gripper_controller
  ${THIS_PACKAGE_INCLUDE_DEPENDS}
)

pluginlib_export_plugin_description_file(
  controller_interface
  rm_connecting_rod_gripper_controller.xml
)

install(
  TARGETS
    rm_connecting_rod_gripper_controller_parameters
    rm_connecting_rod_gripper_controller
  EXPORT rm_connecting_rod_gripper_controller
  RUNTIME DESTINATION bin
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
)

install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(controller_manager REQUIRED)
  find_package(controller_manager_msgs REQUIRED)
  find_package(ament_lint_auto REQUIRED)

  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  add_definitions(-DTEST_FILES_DIRECTORY="${CMAKE_CURRENT_SOURCE_DIR}/test")
  add_definitions(-DTEST_INSTALL_PREFIX="${CMAKE_INSTALL_PREFIX}")

  ament_add_gtest(test_gripper_core
    test/test_gripper_core.cpp
  )
  if(TARGET test_gripper_core)
    target_compile_features(test_gripper_core PUBLIC cxx_std_20)
    target_link_libraries(test_gripper_core rm_connecting_rod_gripper_controller)
  endif()

  ament_add_gtest(test_parameter_validation
    test/test_parameter_validation.cpp
  )
  if(TARGET test_parameter_validation)
    target_compile_features(test_parameter_validation PUBLIC cxx_std_20)
    target_link_libraries(test_parameter_validation rm_connecting_rod_gripper_controller)
  endif()

  ament_add_gtest(test_load_rm_connecting_rod_gripper_controller
    test/test_load_rm_connecting_rod_gripper_controller.cpp
  )
  if(TARGET test_load_rm_connecting_rod_gripper_controller)
    target_compile_features(test_load_rm_connecting_rod_gripper_controller PUBLIC cxx_std_20)
    target_link_libraries(
      test_load_rm_connecting_rod_gripper_controller
      controller_manager::controller_manager
    )
    ament_target_dependencies(
      test_load_rm_connecting_rod_gripper_controller
      controller_manager_msgs
      rclcpp
    )
  endif()
endif()

ament_export_include_directories(
  include
)

ament_export_dependencies(
  ${THIS_PACKAGE_INCLUDE_DEPENDS}
)

ament_package()
