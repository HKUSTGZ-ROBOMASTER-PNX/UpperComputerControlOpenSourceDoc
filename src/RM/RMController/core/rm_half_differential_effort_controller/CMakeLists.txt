cmake_minimum_required(VERSION 3.22)
project(rm_half_differential_effort_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(backward_ros REQUIRED)
find_package(Eigen3 CONFIG REQUIRED)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(THIS_PACKAGE_INCLUDE_DEPENDS
    controller_interface
    hardware_interface
    generate_parameter_library
    nav_msgs
    pluginlib
    rclcpp
    rclcpp_lifecycle
    realtime_tools
    std_srvs
    tf2
    tf2_geometry_msgs
    rm_controller_interface
    tf2_msgs
    rm_watch_dog
)

foreach(Dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
    find_package(${Dependency} REQUIRED)
endforeach()

generate_parameter_library(rm_half_differential_effort_controller_parameters
    src/rm_half_differential_effort_controller.yaml
)

file(GLOB_RECURSE SOURCES "src/*.cpp")

add_library(rm_half_differential_effort_controller SHARED ${SOURCES})

target_include_directories(rm_half_differential_effort_controller PUBLIC
    "$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")

target_link_libraries(rm_half_differential_effort_controller
    rm_half_differential_effort_controller_parameters
    rm_watch_dog::rm_watch_dog
)

ament_target_dependencies(rm_half_differential_effort_controller
    ${THIS_PACKAGE_INCLUDE_DEPENDS}
)

ament_export_include_directories(
    include
)

pluginlib_export_plugin_description_file(controller_interface rm_half_differential_effort_controller.xml)

install(
    TARGETS rm_half_differential_effort_controller_parameters
            rm_half_differential_effort_controller
    EXPORT rm_half_differential_effort_controller
    RUNTIME DESTINATION bin
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
)

install(
    DIRECTORY test/
    DESTINATION share/${PROJECT_NAME}/test
)

if(BUILD_TESTING)
    find_package(ament_lint_auto REQUIRED)
    set(ament_cmake_copyright_FOUND TRUE)
    set(ament_cmake_cpplint_FOUND TRUE)
    ament_lint_auto_find_test_dependencies()
endif()

ament_package()