cmake_minimum_required(VERSION 3.22)
project(morphflight_experiments)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config models
        DESTINATION share/${PROJECT_NAME})

install(PROGRAMS scripts/run_experiment.py
        DESTINATION lib/${PROJECT_NAME})

ament_package()
