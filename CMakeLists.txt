cmake_minimum_required(VERSION 3.5)
project(tracking_planner_standalone)

set(CMAKE_CXX_STANDARD 11)

include_directories(include)

add_executable(tracking_planner_demo
    src/main.cpp
    src/tracking_planner.cpp
)
