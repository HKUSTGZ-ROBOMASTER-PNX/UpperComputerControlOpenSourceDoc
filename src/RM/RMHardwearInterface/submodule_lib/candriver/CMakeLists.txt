cmake_minimum_required(VERSION 3.22)
project(candriver CXX)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O2)
endif()

set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)
set(EXECUTABLE_OUTPUT_PATH ${CMAKE_BINARY_DIR}/test)

include_directories(include)
find_package(ament_cmake REQUIRED)

# lib

add_library(${PROJECT_NAME} 
    SHARED src/candriver.cpp)

target_include_directories(${PROJECT_NAME} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

# test

add_executable(test_candriver_listen test/test_candriver_listen.cpp)
target_link_libraries(test_candriver_listen PRIVATE ${PROJECT_NAME})


add_executable(test_candriver_send test/test_candriver_send.cpp)
target_link_libraries(test_candriver_send PRIVATE ${PROJECT_NAME})

add_executable(test_candriver_dmJ4310 test/test_candriver_dm-J4310.cpp)
target_link_libraries(test_candriver_dmJ4310 PRIVATE ${PROJECT_NAME})

add_executable(test_candriver_dmJ8090 test/test_candriver_dm-J8090.cpp)
target_link_libraries(test_candriver_dmJ8090 PRIVATE ${PROJECT_NAME})

add_executable(test_candriver_sendM3508 test/test_candriver_sendM3508.cpp)
target_link_libraries(test_candriver_sendM3508 PRIVATE ${PROJECT_NAME})

add_executable(test_candriver_sendM2006 test/test_candriver_sendM2006.cpp)
target_link_libraries(test_candriver_sendM2006 PRIVATE ${PROJECT_NAME})

add_executable(test_candriver_sendincreasing test/test_candriver_sendincreasing.cpp)
target_link_libraries(test_candriver_sendincreasing PRIVATE ${PROJECT_NAME})

install(TARGETS ${PROJECT_NAME}
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin
)

# 输出 ${PROJECT_NAME} 变量
message("PROJECT_NAME:" ${PROJECT_NAME})

install(TARGETS ${PROJECT_NAME}
    EXPORT ${PROJECT_NAME}Targets
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin
)

install(TARGETS
    test_candriver_listen test_candriver_send test_candriver_dmJ4310 test_candriver_dmJ8090 test_candriver_sendincreasing
    DESTINATION test/${PROJECT_NAME}
)

install(DIRECTORY include DESTINATION .)

# 导出 CMake 配置，使其他项目能 find_package()
ament_export_targets(${PROJECT_NAME}Targets )
ament_export_include_directories(include)
ament_package()
