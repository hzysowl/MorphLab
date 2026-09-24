cmake_minimum_required(VERSION 3.22)
project(morphflight_core VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(morphflight_core INTERFACE)
target_include_directories(morphflight_core INTERFACE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

option(MORPHFLIGHT_BUILD_TESTS "Build MorphFlight core tests" ON)

if(MORPHFLIGHT_BUILD_TESTS)
    enable_testing()
     find_package(GTest QUIET)
     if(NOT GTest_FOUND)
     message(STATUS "GoogleTest not found locally; fetching via FetchContent")
     include(FetchContent)
        FetchContent_Declare(
            googletest
            GIT_REPOSITORY https://github.com/google/googletest.git
            GIT_TAG        v1.14.0
    )
    set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
    FetchContent_MakeAvailable(googletest)
endif()

add_executable(morphflight_core_tests
    tests/test_types.cpp
    tests/test_coordinate_convention.cpp
    tests/test_backend_interface.cpp
    tests/test_lqr_controller.cpp
)

target_link_libraries(morphflight_core_tests
        PRIVATE morphflight_core GTest::gtest_main
    )
    include(GoogleTest)
    gtest_discover_tests(morphflight_core_tests)
endif()