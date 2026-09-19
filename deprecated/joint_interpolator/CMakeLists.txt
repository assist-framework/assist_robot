cmake_minimum_required(VERSION 3.10)
project(joint_interpolator)

# Default to C++17
set(CMAKE_CXX_STANDARD 17)
add_compile_options(-Wall -Wextra -Wpedantic)


# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_auto REQUIRED)

set(required_dependencies
        "rclcpp"
        "std_msgs"
        )
ament_auto_find_build_dependencies(REQUIRED ${required_dependencies})


file(GLOB_RECURSE HEADER_FILES
    "src/*.h"
    "src/*.inl"
)

file(GLOB_RECURSE SOURCE_FILES
    "src/*.cpp"
)

include_directories(src/)

add_executable(${PROJECT_NAME} ${SOURCE_FILES} ${HEADER_FILES})
ament_target_dependencies(${PROJECT_NAME} rclcpp std_msgs )
target_link_libraries(${PROJECT_NAME} )

install(TARGETS ${PROJECT_NAME}
        DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY
        launch
        DESTINATION share/${PROJECT_NAME}
        )

ament_export_dependencies(${required_dependencies})
ament_auto_package()
