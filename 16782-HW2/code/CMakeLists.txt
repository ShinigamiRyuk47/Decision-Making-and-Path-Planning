cmake_minimum_required(VERSION 3.16.3)
project(planning_hw2)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)


#add_library(hw1 runtest.cpp planner.cpp)
# add_executable(planner_v1 src/planner_v1.cpp)

add_executable(verifier src/verifier.cpp)

add_executable(generator src/gen_start-goal_pairs.cpp)

add_executable(planner src/planner.cpp)

# target_compile_definitions(planner_v1 PRIVATE MAPS_DIR="${CMAKE_SOURCE_DIR}/maps")
# target_compile_definitions(planner_v1 PRIVATE OUTPUT_DIR="${CMAKE_SOURCE_DIR}/output")

target_compile_definitions(planner PRIVATE MAPS_DIR="${CMAKE_SOURCE_DIR}/maps")
target_compile_definitions(planner PRIVATE OUTPUT_DIR="${CMAKE_SOURCE_DIR}/output")

target_compile_definitions(verifier PRIVATE MAPS_DIR="${CMAKE_SOURCE_DIR}/maps")
target_compile_definitions(verifier PRIVATE OUTPUT_DIR="${CMAKE_SOURCE_DIR}/output")

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)