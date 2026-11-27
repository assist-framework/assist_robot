cmake_minimum_required(VERSION 3.10)
project(assist_robot)

set(CMAKE_CXX_STANDARD 17)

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

add_library(${PROJECT_NAME} SHARED ${SOURCE_FILES} ${HEADER_FILES})
target_link_libraries(${PROJECT_NAME} assist_core)

if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    target_compile_options(${PROJECT_NAME} PRIVATE -Wno-maybe-uninitialized)
endif()

assist_create_plugin(${PROJECT_NAME}
    description [[Robot kinematics, state and control primitives for Assist]]
    icon [[
circle-filled 128 390 30 gray
line 128 390 190 300 18 lightgray
circle-filled 190 300 24 orange
line 190 300 302 230 18 lightgray
circle-filled 302 230 24 orange
line 302 230 374 132 18 lightgray
circle-filled 374 132 24 cyan
line 350 116 414 148 12 cyan
]])
