cmake_minimum_required(VERSION 3.5)
project(robot_gui)

# Default to C++17
if (NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 17)
endif ()

if (CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif ()

find_package(Eigen3 REQUIRED )
include_directories(${EIGEN3_INCLUDE_DIR})

find_package(ros2_robot REQUIRED)
find_package(ros2_robot_msgs REQUIRED)
include_directories(${ros2_robot_msgs_INCLUDE_DIRS})

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_auto REQUIRED)

set(required_dependencies
        "rclcpp"
        "std_msgs"
        "ros2_robot"
        "ros2_robot_msgs"
        )
ament_auto_find_build_dependencies(REQUIRED ${required_dependencies})


file(GLOB_RECURSE HEADER_FILES
    "src/*.h"
    "src/*.inl"
)

file(GLOB_RECURSE SOURCE_FILES
    "src/*.cpp"
)

find_package(Threads REQUIRED)

include_directories(src/)

add_executable(${PROJECT_NAME} ${SOURCE_FILES} ${HEADER_FILES})
ament_target_dependencies(${PROJECT_NAME} rclcpp std_msgs ros2_robot ros2_robot_msgs)
target_link_libraries(${PROJECT_NAME} glut GL GLU GLEW Threads::Threads )

install(TARGETS ${PROJECT_NAME}
        DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch
        DESTINATION share/${PROJECT_NAME})

ament_export_dependencies(${required_dependencies})
ament_auto_package()
