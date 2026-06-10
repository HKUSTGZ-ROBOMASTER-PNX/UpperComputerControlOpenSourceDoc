cmake_minimum_required(VERSION 3.8)
project(rm_custom_ik_controller)

find_package(ament_cmake REQUIRED)
find_package(generate_parameter_library REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(pluginlib REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning REQUIRED)

set(THIS_PACKAGE_DEPENDENCIES
    rclcpp
    rclcpp_components
    sensor_msgs
    std_msgs
    std_srvs
    trajectory_msgs
    geometry_msgs
    tf2
    tf2_ros
    moveit_core
    moveit_ros_planning
)

generate_parameter_library(rm_custom_ik_controller_parameters
    src/rm_custom_ik_controller.yaml
)

add_library(rm_custom_ik_controller_component SHARED
    src/rm_custom_ik_controller.cpp
)

target_compile_features(rm_custom_ik_controller_component PUBLIC cxx_std_20)

target_include_directories(rm_custom_ik_controller_component
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    target_compile_options(rm_custom_ik_controller_component PRIVATE -Wall -Wextra -Wpedantic -finline-functions)
endif()

ament_target_dependencies(rm_custom_ik_controller_component
    ${THIS_PACKAGE_DEPENDENCIES}
)

target_link_libraries(rm_custom_ik_controller_component
    rm_custom_ik_controller_parameters
)

add_executable(rm_custom_ik_controller_node
    src/main.cpp
)

target_compile_features(rm_custom_ik_controller_node PUBLIC cxx_std_20)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    target_compile_options(rm_custom_ik_controller_node PRIVATE -Wall -Wextra -Wpedantic -finline-functions)
endif()

target_link_libraries(rm_custom_ik_controller_node
    rm_custom_ik_controller_component
)

ament_target_dependencies(rm_custom_ik_controller_node
    rclcpp
)

rclcpp_components_register_nodes(rm_custom_ik_controller_component "rm_custom_ik_controller::RmCustomIkController")
pluginlib_export_plugin_description_file(rclcpp_components rm_custom_ik_controller.xml)

install(TARGETS rm_custom_ik_controller_node
    DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS rm_custom_ik_controller_component
    rm_custom_ik_controller_parameters
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
)

install(DIRECTORY include/
    DESTINATION include/
)

install(FILES rm_custom_ik_controller.xml
    DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY launch config
    DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
    find_package(ament_lint_auto REQUIRED)
    find_package(ament_cmake_gtest REQUIRED)
    find_package(ament_index_cpp REQUIRED)

    set(ament_cmake_copyright_FOUND TRUE)
    set(ament_cmake_cpplint_FOUND TRUE)
    set(ament_cmake_uncrustify_FOUND TRUE)
    ament_lint_auto_find_test_dependencies()

    ament_add_gtest(test_parameter_validation
        test/test_parameter_validation.cpp
    )
    if(TARGET test_parameter_validation)
        target_compile_features(test_parameter_validation PUBLIC cxx_std_20)
        target_link_libraries(test_parameter_validation rm_custom_ik_controller_component)
        ament_target_dependencies(test_parameter_validation rclcpp)
    endif()

    ament_add_gtest(test_pose_compare
        test/test_pose_compare.cpp
    )
    if(TARGET test_pose_compare)
        target_compile_features(test_pose_compare PUBLIC cxx_std_20)
        target_include_directories(test_pose_compare PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
        ament_target_dependencies(test_pose_compare rclcpp geometry_msgs)
    endif()

    ament_add_gtest(test_target_dedup_state
        test/test_target_dedup_state.cpp
    )
    if(TARGET test_target_dedup_state)
        target_compile_features(test_target_dedup_state PUBLIC cxx_std_20)
        target_include_directories(test_target_dedup_state PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
        ament_target_dependencies(test_target_dedup_state rclcpp geometry_msgs)
    endif()

    ament_add_gtest(test_tip_link_policy
        test/test_tip_link_policy.cpp
    )
    if(TARGET test_tip_link_policy)
        target_compile_features(test_tip_link_policy PUBLIC cxx_std_20)
        target_include_directories(test_tip_link_policy PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
    endif()

    ament_add_gtest(test_init_moveit_integration
        test/test_init_moveit_integration.cpp
    )
    if(TARGET test_init_moveit_integration)
        target_compile_features(test_init_moveit_integration PUBLIC cxx_std_20)
        target_link_libraries(test_init_moveit_integration rm_custom_ik_controller_component)
        ament_target_dependencies(test_init_moveit_integration rclcpp ament_index_cpp)
    endif()
endif()

ament_package()
