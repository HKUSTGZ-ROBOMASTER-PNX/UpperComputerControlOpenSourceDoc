cmake_minimum_required(VERSION 3.8)
project(rm_candevice_hardware_interface)

# 设置C++版本 -std=c++20
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(POLICY CMP0148)
  cmake_policy(SET CMP0148 OLD)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O2)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(candriver REQUIRED)
find_package(turncounter REQUIRED)
find_package(synchronousbelt REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rm_hardware_interface REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)


### base plugin part


add_library(can_device_interface INTERFACE)
add_library(${PROJECT_NAME}::can_device_interface ALIAS can_device_interface)
target_compile_features(can_device_interface INTERFACE c_std_99 cxx_std_17)
target_include_directories(can_device_interface INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/rm_candevice_hardware_interface>
)
target_link_libraries(can_device_interface INTERFACE ${pluginlib_TARGETS})

# Install headers
install(DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

# Install library and export targets
install(TARGETS can_device_interface
  EXPORT export_can_device_interface
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(EXPORT export_can_device_interface
  NAMESPACE ${PROJECT_NAME}::
  DESTINATION share/${PROJECT_NAME}/cmake
)

ament_export_targets(
  export_can_device_interface
)

## hardware interface part

add_library(${PROJECT_NAME} SHARED src/rm_candevice_hardware_interface.cpp)
ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  hardware_interface
  pluginlib
  rclcpp_lifecycle
  realtime_tools
  rm_hardware_interface
)

target_link_libraries(${PROJECT_NAME}
  candriver::candriver
)

target_include_directories(${PROJECT_NAME}
  PUBLIC
  include
)

ament_export_include_directories(
  include
)

pluginlib_export_plugin_description_file(hardware_interface rm_candevice_hardware_interface.xml)

install(FILES
  rm_candevice_hardware_interface.xml
  DESTINATION share/${PROJECT_NAME}
)

install(TARGETS ${PROJECT_NAME}
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin
)

ament_export_libraries(${PROJECT_NAME})

# test part
install(
  DIRECTORY test/
  DESTINATION share/${PROJECT_NAME}/test
)

## plugin part


add_library(motor_device_interface SHARED
  src/motors/dji_motor_interface.cpp
  src/motors/dji_motor_debug.cpp
  src/motors/dm_motor_interface.cpp
  src/motors/dm_motor_debug.cpp
)
target_include_directories(motor_device_interface INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)

ament_target_dependencies(motor_device_interface
  rclcpp
  rclcpp_lifecycle
  hardware_interface
  realtime_tools
  rm_hardware_interface
)
target_link_libraries(motor_device_interface
  candriver::candriver
  synchronousbelt::synchronousbelt
  turncounter::turncounter
  can_device_interface
)

# 这个无论是哪个插件，第一个参数必须是基类的完整包名
pluginlib_export_plugin_description_file(${PROJECT_NAME} motor_device_interface.xml)

install(FILES
  motor_device_interface.xml
  DESTINATION share/${PROJECT_NAME}
)

ament_export_libraries(motor_device_interface)


install(TARGETS motor_device_interface
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin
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
