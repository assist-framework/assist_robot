cmake_minimum_required(VERSION 3.10)
project(assist_robot_ur)

set(CMAKE_CXX_STANDARD 17)
add_compile_options(-Wall -Wextra -Wpedantic)

include_directories(src/)

file(GLOB_RECURSE HEADER_FILES
    "src/*.h"
    "src/*.inl"
)

file(GLOB_RECURSE SOURCE_FILES
    "src/*.cpp"
)

find_package(assist_core REQUIRED)
find_package(assist_robot REQUIRED)
#find_package(ur_robot_driver REQUIRED)
#find_package(rclcpp REQUIRED)

find_package(assist_core REQUIRED)

colcon_link_libraries(${PROJECT_NAME}
    ur_client_library
    ur_robot_driver
    rclcpp
)

add_library(${PROJECT_NAME} SHARED ${SOURCE_FILES} ${HEADER_FILES} )
target_link_libraries(${PROJECT_NAME}
    assist_core
)

assist_create_plugin(${PROJECT_NAME})
