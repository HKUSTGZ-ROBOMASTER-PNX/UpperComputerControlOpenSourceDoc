# Copyright (2019-2020) Robotics Systems Lab - ETH Zurich:
# Markus Staeuble, Jonas Junger, Johannes Pankert, Philipp Leemann,
# Tom Lankhorst, Samuel Bachmann, Gabriel Hottiger, Lennert Nachtigall,
# Mario Mauerer, Remo Diethelm
#
# This file is part of the soem_interface_rsl.
#
# The soem_interface_rsl is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# The seom_interface is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with the soem_interface_rsl.  If not, see <https://www.gnu.org/licenses/>.

cmake_minimum_required(VERSION 3.8)
project(rm_ecat2can)

# Set C++ standard
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall)
# add_compile_options(-Werror)
add_definitions(-DMELO_USE_COUT)

# Add RPATH settings
set(CMAKE_INSTALL_RPATH "${CMAKE_INSTALL_PREFIX}/lib")
set(CMAKE_BUILD_WITH_INSTALL_RPATH TRUE)
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)

find_package(ament_cmake REQUIRED)
find_package(message_logger REQUIRED)
find_package(soem_rsl REQUIRED)
find_package(soem_interface_rsl REQUIRED)
find_package(candriver REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(rclcpp REQUIRED)
find_package(generate_parameter_library REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)


include_directories(
  include
)

generate_parameter_library(
  master_config
  src/config/master_config.yaml
)

generate_parameter_library(
  slave_config
  src/config/slave_config.yaml
)

add_executable(
  ${PROJECT_NAME}
  src/${PROJECT_NAME}/rm_ecat2can_slave.cpp
  src/${PROJECT_NAME}/rm_ecat2can_master.cpp
  src/main.cpp
)
target_link_libraries(${PROJECT_NAME}
  message_logger::message_logger
  soem_rsl::soem_rsl
  soem_interface_rsl::soem_interface_rsl
  candriver::candriver
  master_config
  slave_config
)

ament_target_dependencies(${PROJECT_NAME}
  realtime_tools
  std_msgs
  std_srvs
  rclcpp)

install(TARGETS ${PROJECT_NAME} master_config slave_config
  EXPORT ${PROJECT_NAME}Targets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

install(TARGETS ${PROJECT_NAME}
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION include/${PROJECT_NAME}
)

install(
  DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

install(
  DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

ament_package()
