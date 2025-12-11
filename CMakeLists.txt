cmake_minimum_required(VERSION 3.10)
project(las_processing)

# 查找 PCL 包
find_package(PCL 1.8 REQUIRED)

# 设置 C++ 标准
set(CMAKE_CXX_STANDARD 11)

# 包含头文件目录
include_directories(
    ${PCL_INCLUDE_DIRS}
    ${PROJECT_SOURCE_DIR}/include
)

# 将 src 目录下的所有 .cpp 文件添加到可执行文件中
file(GLOB SOURCES "src/*.cpp")

# 添加可执行文件
add_executable(las_processor ${SOURCES})

target_link_libraries(las_processor ${PCL_LIBRARIES})