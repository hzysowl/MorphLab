cmake_minimum_required(VERSION 3.22)
project(morphflight_bridge)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(morphflight_msgs REQUIRED)

# Core + backend as subdirectories (not installed)
set(MORPHFLIGHT_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(MORPHFLIGHT_MUJOCO_BUILD_TESTS OFF CACHE BOOL "" FORCE)
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../../../core
                 ${CMAKE_CURRENT_BINARY_DIR}/core_build)
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../../../backends/mujoco
                 ${CMAKE_CURRENT_BINARY_DIR}/mujoco_backend_build)

set(MUJOCO_ROOT "$ENV{HOME}/ros2_ws/install/mujoco_vendor/opt/mujoco_vendor")
find_library(MUJOCO_LIBRARY NAMES mujoco
    PATHS "${MUJOCO_ROOT}/lib" NO_DEFAULT_PATH REQUIRED)

add_executable(vector_pendulum_node src/vector_pendulum_node.cpp)
target_include_directories(vector_pendulum_node PRIVATE
    include
    "${MUJOCO_ROOT}/include"
)
target_link_libraries(vector_pendulum_node
    morphflight_mujoco_backend
    "${MUJOCO_LIBRARY}"
)
ament_target_dependencies(vector_pendulum_node
    rclcpp std_msgs morphflight_msgs ament_index_cpp)

install(TARGETS vector_pendulum_node
    DESTINATION lib/${PROJECT_NAME})

ament_package()