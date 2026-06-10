cmake_minimum_required(VERSION 3.22)
project(turncounter CXX)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O2)
endif()

find_package(ament_cmake REQUIRED)

add_library(${PROJECT_NAME}  
    SHARED src/turncounter.cpp)

target_include_directories(${PROJECT_NAME} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

install(TARGETS ${PROJECT_NAME} 
    EXPORT ${PROJECT_NAME}Targets
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
)

install(DIRECTORY include DESTINATION .)

# 导出 CMake 配置，使其他项目能 find_package()
ament_export_targets(${PROJECT_NAME}Targets )
ament_export_include_directories(include)
ament_package()
