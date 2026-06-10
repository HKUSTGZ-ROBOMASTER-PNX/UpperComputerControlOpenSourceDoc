cmake_minimum_required(VERSION 3.8)
project(rm26_auto_up_bench)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(THIS_PACKAGE_INCLUDE_DEPENDS
    generate_parameter_library
    geometry_msgs
    rclcpp
    rclcpp_action
    rm_message
    rm_controller_interface
    std_msgs
    std_srvs
)

find_package(ament_cmake REQUIRED)

foreach(Dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
    find_package(${Dependency} REQUIRED)
endforeach()

generate_parameter_library(rm26_auto_up_bench_parameters
    src/rm26_auto_up_bench_parameters.yaml
)

set(SOURCES
    src/rm26_auto_up_bench.cpp
)

add_library(${PROJECT_NAME} SHARED ${SOURCES})

target_include_directories(${PROJECT_NAME}
    PUBLIC
        "$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>"
        "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")

target_link_libraries(${PROJECT_NAME}
    rm26_auto_up_bench_parameters
)

ament_target_dependencies(${PROJECT_NAME}
    ${THIS_PACKAGE_INCLUDE_DEPENDS}
)

add_executable(rm26_auto_up_bench_node
    src/rm26_auto_up_bench_node.cpp
)

target_link_libraries(rm26_auto_up_bench_node
    ${PROJECT_NAME}
)

ament_target_dependencies(rm26_auto_up_bench_node
    rclcpp
)

install(
    TARGETS ${PROJECT_NAME}
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
)

install(
    TARGETS rm26_auto_up_bench_node
    DESTINATION lib/${PROJECT_NAME}
)

install(
    DIRECTORY include/
    DESTINATION include/${PROJECT_NAME}
)

install(
    DIRECTORY launch config
    DESTINATION share/${PROJECT_NAME}
)

ament_export_include_directories(
    include
)

ament_export_dependencies(
    ${THIS_PACKAGE_INCLUDE_DEPENDS}
)

if(BUILD_TESTING)
    find_package(ament_lint_auto REQUIRED)
    find_package(ament_cmake_gtest REQUIRED)
    # the following line skips the linter which checks for copyrights
    # comment the line when a copyright and license is added to all source files
    set(ament_cmake_copyright_FOUND TRUE)
    # the following line skips cpplint (only works in a git repo)
    # comment the line when this package is in a git repo and when
    # a copyright and license is added to all source files
    set(ament_cmake_cpplint_FOUND TRUE)
    set(ament_cmake_uncrustify_FOUND TRUE)
    ament_lint_auto_find_test_dependencies()

    ament_add_gtest(test_rm26_auto_up_bench
        test/test_rm26_auto_up_bench.cpp
    )
    if(TARGET test_rm26_auto_up_bench)
        target_compile_features(test_rm26_auto_up_bench PUBLIC cxx_std_17)
        target_link_libraries(test_rm26_auto_up_bench ${PROJECT_NAME})
        ament_target_dependencies(test_rm26_auto_up_bench
            rclcpp
            rclcpp_action
            rm_controller_interface
            rm_message
            std_srvs
        )
    endif()
endif()

ament_package()
