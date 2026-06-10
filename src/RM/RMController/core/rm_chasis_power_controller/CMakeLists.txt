cmake_minimum_required(VERSION 3.22)
project(rm_chasis_power_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(backward_ros REQUIRED)
find_package(Eigen3 CONFIG REQUIRED)
find_package(std_srvs REQUIRED)

# C++20
set(CMAKE_CXX_STANDARD 20)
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
  std_srvs
  rm_controller_interface
  tf2_msgs
)

foreach(Dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()

generate_parameter_library(rm_chasis_power_controller_parameters
  src/rm_chasis_power_controller.yaml
)

generate_parameter_library(param_fit_controller_parameters
  src/param_fit_controller/param_fit_controller.yaml
)

add_library(rm_chasis_power_controller SHARED 
  src/control.cpp
  src/frame.cpp
  src/param_fit_controller/param_fit_controller.cpp
)

target_include_directories(rm_chasis_power_controller PUBLIC
  "$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")

target_link_libraries(rm_chasis_power_controller
  rm_chasis_power_controller_parameters
  param_fit_controller_parameters
)

ament_target_dependencies(rm_chasis_power_controller
  ${THIS_PACKAGE_INCLUDE_DEPENDS}
)

ament_export_include_directories(
  include
)

pluginlib_export_plugin_description_file(controller_interface rm_chasis_power_controller.xml)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  TARGETS rm_chasis_power_controller_parameters rm_chasis_power_controller
  EXPORT rm_chasis_power_controller
  RUNTIME DESTINATION bin
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
)

install(
  DIRECTORY test/
  DESTINATION share/${PROJECT_NAME}/test
)

install(
  DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

if(BUILD_TESTING)
  find_package(GTest REQUIRED)
  
  # RLS Fitter Unit Tests
  add_executable(test_rls_fitter test/param_fit/test_rls_fitter.cpp)
  target_include_directories(test_rls_fitter PRIVATE
    include
  )
  target_link_libraries(test_rls_fitter
    GTest::GTest
    GTest::Main
    Eigen3::Eigen
  )
  add_test(NAME test_rls_fitter COMMAND test_rls_fitter)
  
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  set(ament_cmake_cppcheck_FOUND TRUE)
  set(ament_cmake_flake8_FOUND TRUE)
  set(ament_cmake_lint_cmake_FOUND TRUE)
  set(ament_cmake_pep257_FOUND TRUE)
  set(ament_cmake_uncrustify_FOUND TRUE)
  set(ament_cmake_xmllint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
