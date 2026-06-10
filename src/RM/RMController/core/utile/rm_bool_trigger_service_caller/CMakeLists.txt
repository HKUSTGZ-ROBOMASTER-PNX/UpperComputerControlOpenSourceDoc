cmake_minimum_required(VERSION 3.8)
project(rm_bool_trigger_service_caller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(generate_parameter_library REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(pluginlib REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

set(THIS_PACKAGE_DEPENDENCIES
    rclcpp
    rclcpp_components
    std_msgs
    std_srvs
)

generate_parameter_library(rm_bool_trigger_service_caller_parameters
    src/rm_bool_trigger_service_caller_parameters.yaml
)

add_library(rm_bool_trigger_service_caller_component SHARED
    src/rm_bool_trigger_service_caller.cpp
)

target_compile_features(rm_bool_trigger_service_caller_component PUBLIC cxx_std_17)

target_include_directories(rm_bool_trigger_service_caller_component
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(rm_bool_trigger_service_caller_component
    ${THIS_PACKAGE_DEPENDENCIES}
)

target_link_libraries(rm_bool_trigger_service_caller_component
    rm_bool_trigger_service_caller_parameters
)

add_executable(rm_bool_trigger_service_caller_node
    src/main.cpp
)

target_compile_features(rm_bool_trigger_service_caller_node PUBLIC cxx_std_17)

target_link_libraries(rm_bool_trigger_service_caller_node
    rm_bool_trigger_service_caller_component
)

ament_target_dependencies(rm_bool_trigger_service_caller_node
    rclcpp
)

rclcpp_components_register_nodes(
    rm_bool_trigger_service_caller_component
    "rm_bool_trigger_service_caller::RmBoolTriggerServiceCaller"
)
pluginlib_export_plugin_description_file(rclcpp_components rm_bool_trigger_service_caller.xml)

install(TARGETS rm_bool_trigger_service_caller_node
    DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS
    rm_bool_trigger_service_caller_component
    rm_bool_trigger_service_caller_parameters
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
)

install(DIRECTORY include/
    DESTINATION include/
)

install(FILES rm_bool_trigger_service_caller.xml
    DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY config
    DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    find_package(ament_lint_auto REQUIRED)
    set(ament_cmake_copyright_FOUND TRUE)
    set(ament_cmake_cpplint_FOUND TRUE)
    set(ament_cmake_uncrustify_FOUND TRUE)
    ament_lint_auto_find_test_dependencies()

    ament_add_gtest(test_rm_bool_trigger_service_caller
        test/test_rm_bool_trigger_service_caller.cpp
    )
    if(TARGET test_rm_bool_trigger_service_caller)
        target_compile_features(test_rm_bool_trigger_service_caller PUBLIC cxx_std_17)
        target_link_libraries(
            test_rm_bool_trigger_service_caller
            rm_bool_trigger_service_caller_component
        )
        ament_target_dependencies(test_rm_bool_trigger_service_caller
            rclcpp
            std_msgs
            std_srvs
        )
    endif()
endif()

ament_package()
