cmake_minimum_required(VERSION 3.22)
project(arm_trajectory_record_replay)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)

add_executable(trajectory_recorder_node
  src/trajectory_recorder_node.cpp
  src/trajectory_recorder_main.cpp
)

target_include_directories(trajectory_recorder_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_compile_features(trajectory_recorder_node PUBLIC cxx_std_17)

ament_target_dependencies(trajectory_recorder_node
  rclcpp
  sensor_msgs
  trajectory_msgs
  std_srvs
)

add_executable(trajectory_player_node
  src/trajectory_player_node.cpp
  src/trajectory_player_main.cpp
)

target_include_directories(trajectory_player_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_compile_features(trajectory_player_node PUBLIC cxx_std_17)

ament_target_dependencies(trajectory_player_node
  rclcpp
  sensor_msgs
  trajectory_msgs
  std_srvs
  yaml_cpp_vendor
)

target_link_libraries(trajectory_player_node
  yaml-cpp::yaml-cpp
)

install(TARGETS
  trajectory_recorder_node
  trajectory_player_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include/
)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch/
)

install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config/
)

install(FILES README.md
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
