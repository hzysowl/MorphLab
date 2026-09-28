cmake_minimum_required(VERSION 3.22)
project(morphflight_mujoco_backend VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# ---- Reuse core (do not rebuild if already a target) ----
if(NOT TARGET morphflight_core)
    add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../../core
                     ${CMAKE_CURRENT_BINARY_DIR}/core_build)
endif()

# ---- Locate MuJoCo from mujoco_vendor ----
set(MUJOCO_ROOT "$ENV{HOME}/ros2_ws/install/mujoco_vendor/opt/mujoco_vendor"
    CACHE PATH "MuJoCo install root (from mujoco_vendor)")

if(NOT EXISTS "${MUJOCO_ROOT}/include/mujoco/mujoco.h")
    message(FATAL_ERROR "MuJoCo header not found under ${MUJOCO_ROOT}")
endif()

find_library(MUJOCO_LIBRARY
    NAMES mujoco
    PATHS "${MUJOCO_ROOT}/lib"
    NO_DEFAULT_PATH
    REQUIRED)
message(STATUS "MuJoCo library: ${MUJOCO_LIBRARY}")

# ---- Backend library ----
add_library(morphflight_mujoco_backend STATIC
    src/vector_pendulum_mujoco_backend.cpp
    src/cartpole_mujoco_backend.cpp)

target_include_directories(morphflight_mujoco_backend PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    "${MUJOCO_ROOT}/include"
)

target_link_libraries(morphflight_mujoco_backend PUBLIC
    morphflight_core
    "${MUJOCO_LIBRARY}"
)

set_target_properties(morphflight_mujoco_backend PROPERTIES
    BUILD_RPATH "${MUJOCO_ROOT}/lib"
    INSTALL_RPATH "${MUJOCO_ROOT}/lib"
)

# ---- Tests ----
option(MORPHFLIGHT_MUJOCO_BUILD_TESTS "Build MuJoCo backend tests" ON)
if(MORPHFLIGHT_MUJOCO_BUILD_TESTS)
    enable_testing()
    find_package(GTest REQUIRED)

    add_executable(morphflight_mujoco_backend_tests
        tests/test_vector_pendulum_backend.cpp
        tests/test_cartpole_backend.cpp)
    target_link_libraries(morphflight_mujoco_backend_tests
        PRIVATE morphflight_mujoco_backend GTest::gtest_main)

    target_compile_definitions(morphflight_mujoco_backend_tests
        PRIVATE TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/tests/data")

    set_target_properties(morphflight_mujoco_backend_tests PROPERTIES
        BUILD_RPATH "${MUJOCO_ROOT}/lib"
    )

    include(GoogleTest)
    gtest_discover_tests(morphflight_mujoco_backend_tests)
endif()
