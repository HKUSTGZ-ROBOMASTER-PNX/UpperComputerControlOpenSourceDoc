cmake_minimum_required(VERSION 3.22)
project(rm_watch_dog CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)

# 纯头文件库，无需编译
add_library(${PROJECT_NAME} INTERFACE)

# 指定公开的头文件目录
target_include_directories(${PROJECT_NAME} INTERFACE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

# 安装头文件
install(DIRECTORY include/
    DESTINATION include
    FILES_MATCHING PATTERN "*.hpp"
)

# 安装目标（INTERFACE 库不需要 LIBRARY/ARCHIVE/RUNTIME）
install(TARGETS ${PROJECT_NAME}
    EXPORT ${PROJECT_NAME}Targets
    INCLUDES DESTINATION include
)

# CMake 导出配置（注意：INTERFACE 库不用 HAS_LIBRARY_TARGET）
ament_export_targets(${PROJECT_NAME}Targets)
ament_export_include_directories(include)
ament_package()