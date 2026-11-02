cmake_minimum_required(VERSION 3.10)
project(assist_robot_ur_gl)

set(CMAKE_CXX_STANDARD 20)

find_package( Eigen3 REQUIRED )
include_directories(${EIGEN3_INCLUDE_DIR})

include_directories(src/)

file(GLOB_RECURSE HEADER_FILES
    "src/*.h"
    "src/*.inl"
)

file(GLOB_RECURSE SOURCE_FILES
    "src/*.cpp"
)

find_package(assist_core REQUIRED)
find_package(assist_gl REQUIRED)
find_package(assist_robot REQUIRED)
find_package(assist_robot_ur REQUIRED)

add_library(${PROJECT_NAME} SHARED ${SOURCE_FILES} ${HEADER_FILES})
target_link_libraries(${PROJECT_NAME} assist_core assist_gl assist_robot assist_robot_ur)

assist_create_plugin(${PROJECT_NAME}
    description [[3D model of the UrRobot block in the OpenGL views]]
    persistence [[silent]]
    auto-load [[
assist_robot_ur
assist_gl
]])
