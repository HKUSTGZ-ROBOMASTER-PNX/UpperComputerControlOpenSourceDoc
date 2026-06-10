cmake_minimum_required(VERSION 3.8)
project(rm_arm_pose_sender)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)

# include directories
include_directories(include)

# library
add_library(${PROJECT_NAME}_node SHARED
  src/arm_pose_sender_node.cpp
)

ament_target_dependencies(${PROJECT_NAME}_node
  rclcpp
  rclcpp_components
  std_msgs
  trajectory_msgs
)

rclcpp_components_register_node(${PROJECT_NAME}_node
  PLUGIN "rm_arm_pose_sender::ArmPoseSenderNode"
  EXECUTABLE ${PROJECT_NAME}
)

# executable
add_executable(arm_pose_sender_node
  src/main.cpp
)

target_link_libraries(arm_pose_sender_node
  ${PROJECT_NAME}_node
)

ament_target_dependencies(arm_pose_sender_node
  rclcpp
)

# install
install(TARGETS
  ${PROJECT_NAME}_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS
  arm_pose_sender_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  include/
  DESTINATION include
)

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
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
