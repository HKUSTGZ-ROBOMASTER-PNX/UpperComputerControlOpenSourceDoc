cmake_minimum_required(VERSION 3.8)
project(rm26_ui_hub)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rm_ui REQUIRED)
find_package(rm_message REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(pluginlib REQUIRED)

include_directories(
  include
)

# general part

add_library(${PROJECT_NAME}_GENERAL SHARED
src/general_ui_drawer.cpp)

target_include_directories(${PROJECT_NAME}_GENERAL PUBLIC
  "$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>")

ament_target_dependencies(${PROJECT_NAME}_GENERAL
  rclcpp
  rclcpp_components
  rm_message
  rm_ui
  sensor_msgs
  std_msgs
)

install(TARGETS
  ${PROJECT_NAME}_GENERAL
  LIBRARY DESTINATION lib
)

# MasterSlaveArmUI

add_library(
  master_slave_arm_ui SHARED
  src/application/rm26_master_slave_arm_ui.cpp
)

target_include_directories(master_slave_arm_ui PUBLIC
  "$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>")

target_compile_definitions(master_slave_arm_ui
  PRIVATE "MASTER_SLAVE_ARM_UI_BUILDING_DLL")

target_link_libraries(master_slave_arm_ui
  ${PROJECT_NAME}_GENERAL
)

rclcpp_components_register_node(master_slave_arm_ui
  PLUGIN "rm26_ui_hub::MasterSlaveArmUI"
  EXECUTABLE master_slave_arm_ui_node
)

install(TARGETS
  master_slave_arm_ui
  master_slave_arm_ui_node
  LIBRARY DESTINATION lib
)

# SupporterStateUI

add_library(
  supporter_state_ui SHARED
  src/application/rm26_supporter_state_ui.cpp
)

target_include_directories(supporter_state_ui PUBLIC
  "$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>")

target_compile_definitions(supporter_state_ui
  PRIVATE "SUPPORTER_STATE_UI_BUILDING_DLL")

target_link_libraries(supporter_state_ui
  ${PROJECT_NAME}_GENERAL
)

rclcpp_components_register_node(supporter_state_ui
  PLUGIN "rm26_ui_hub::SupporterStateUI"
  EXECUTABLE supporter_state_ui_node
)

install(TARGETS
  supporter_state_ui
  supporter_state_ui_node
  LIBRARY DESTINATION lib
)

# StringTopicUI

add_library(
  string_topic_ui SHARED
  src/application/rm26_string_topic_ui.cpp
)

target_include_directories(string_topic_ui PUBLIC
  "$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>")

target_compile_definitions(string_topic_ui
  PRIVATE "STRING_TOPIC_UI_BUILDING_DLL")

target_link_libraries(string_topic_ui
  ${PROJECT_NAME}_GENERAL
)

rclcpp_components_register_node(string_topic_ui
  PLUGIN "rm26_ui_hub::StringTopicUI"
  EXECUTABLE string_topic_ui_node
)

install(TARGETS
  string_topic_ui
  string_topic_ui_node
  LIBRARY DESTINATION lib
)

# ChassisControlSourceUI

add_library(
  chassis_control_source_ui SHARED
  src/application/rm26_chassis_control_source_ui.cpp
)

target_include_directories(chassis_control_source_ui PUBLIC
  "$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>")

target_compile_definitions(chassis_control_source_ui
  PRIVATE "CHASSIS_CONTROL_SOURCE_UI_BUILDING_DLL")

target_link_libraries(chassis_control_source_ui
  ${PROJECT_NAME}_GENERAL
)

ament_target_dependencies(chassis_control_source_ui
  rclcpp
  rclcpp_components
  rm_message
  rm_ui
)

rclcpp_components_register_node(chassis_control_source_ui
  PLUGIN "rm26_ui_hub::ChassisControlSourceUI"
  EXECUTABLE chassis_control_source_ui_node
)

install(TARGETS
  chassis_control_source_ui
  chassis_control_source_ui_node
  LIBRARY DESTINATION lib
)

# EnergyUnitControlUI

add_library(
  energy_unit_control_ui SHARED
  src/application/rm26_energy_unit_control_ui.cpp
)

target_include_directories(energy_unit_control_ui PUBLIC
  "$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>")

target_compile_definitions(energy_unit_control_ui
  PRIVATE "ENERGY_UNIT_CONTROL_UI_BUILDING_DLL")

target_link_libraries(energy_unit_control_ui
  ${PROJECT_NAME}_GENERAL
)

ament_target_dependencies(energy_unit_control_ui
  rclcpp
  rclcpp_components
  rm_ui
  std_msgs
  std_srvs
)

rclcpp_components_register_node(energy_unit_control_ui
  PLUGIN "rm26_ui_hub::EnergyUnitControlUI"
  EXECUTABLE energy_unit_control_ui_node
)

install(TARGETS
  energy_unit_control_ui
  energy_unit_control_ui_node
  LIBRARY DESTINATION lib
)


# GripperStateUI

add_library(
  gripper_state_ui SHARED
  src/application/rm26_gripper_state_ui.cpp
)

target_include_directories(gripper_state_ui PUBLIC
  "$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>")

target_compile_definitions(gripper_state_ui
  PRIVATE "GRIPPER_STATE_UI_BUILDING_DLL")

target_link_libraries(gripper_state_ui
  ${PROJECT_NAME}_GENERAL
)

rclcpp_components_register_node(gripper_state_ui
  PLUGIN "rm26_ui_hub::GripperStateUI"
  EXECUTABLE gripper_state_ui_node
)

install(TARGETS
  gripper_state_ui
  gripper_state_ui_node
  LIBRARY DESTINATION lib
)

# LineUI

add_library(
  line_ui SHARED
  src/application/rm26_line_ui.cpp
)

target_include_directories(line_ui PUBLIC
  "$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>")

target_compile_definitions(line_ui
  PRIVATE "LINE_UI_BUILDING_DLL")

target_link_libraries(line_ui
  ${PROJECT_NAME}_GENERAL
)

rclcpp_components_register_node(line_ui
  PLUGIN "rm26_ui_hub::LineUI"
  EXECUTABLE line_ui_node
)

install(TARGETS
  line_ui
  line_ui_node
  LIBRARY DESTINATION lib
)

# RotateZVelocityUI

add_library(
  rotate_z_velocity_ui SHARED
  src/application/rm26_rotate_z_velocity_ui.cpp
)

target_include_directories(rotate_z_velocity_ui PUBLIC
  "$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>")

target_compile_definitions(rotate_z_velocity_ui
  PRIVATE "ROTATE_Z_VELOCITY_UI_BUILDING_DLL")

target_link_libraries(rotate_z_velocity_ui
  ${PROJECT_NAME}_GENERAL
)

ament_target_dependencies(rotate_z_velocity_ui
  geometry_msgs
  rclcpp
  rclcpp_components
  rm_message
  rm_ui
  std_msgs
)

rclcpp_components_register_node(rotate_z_velocity_ui
  PLUGIN "rm26_ui_hub::RotateZVelocityUI"
  EXECUTABLE rotate_z_velocity_ui_node
)

install(TARGETS
  rotate_z_velocity_ui
  rotate_z_velocity_ui_node
  LIBRARY DESTINATION lib
)


# install


install(DIRECTORY
  include/
  DESTINATION include
)

install(DIRECTORY
  launch/
  # config/
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  get_filename_component(RM_UI_PREFIX "${rm_ui_DIR}/../../.." ABSOLUTE)
  get_filename_component(RM_MESSAGE_PREFIX "${rm_message_DIR}/../../.." ABSOLUTE)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  set(ament_cmake_uncrustify_ADDITIONAL_ARGS
    CONFIG_FILE "${CMAKE_CURRENT_SOURCE_DIR}/uncrustify_4_spaces.cfg"
  )
  ament_lint_auto_find_test_dependencies()

  ament_add_gtest(test_rm26_ui_hub
    test/test_rm26_ui_hub.cpp
  )
  if(TARGET test_rm26_ui_hub)
    target_compile_features(test_rm26_ui_hub PUBLIC cxx_std_17)
    target_link_libraries(test_rm26_ui_hub
      master_slave_arm_ui
      supporter_state_ui
      string_topic_ui
      chassis_control_source_ui
      gripper_state_ui
      energy_unit_control_ui
      line_ui
      rotate_z_velocity_ui
      ${PROJECT_NAME}_GENERAL
    )
    ament_target_dependencies(test_rm26_ui_hub
      geometry_msgs
      rclcpp
      rm_message
      rm_ui
      sensor_msgs
      std_msgs
      std_srvs
    )
    set_tests_properties(test_rm26_ui_hub PROPERTIES
      ENVIRONMENT
      "LD_LIBRARY_PATH=${RM_UI_PREFIX}/lib:${RM_MESSAGE_PREFIX}/lib:/opt/ros/jazzy/lib:$ENV{LD_LIBRARY_PATH}")
  endif()
endif()

ament_package()
