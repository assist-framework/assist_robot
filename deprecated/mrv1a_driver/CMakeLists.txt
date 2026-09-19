cmake_minimum_required(VERSION 3.10)
project(mrv1a_driver)

# Default to C++17
#if (NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 17)
#endif ()

if (CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif ()

find_package( Eigen3 REQUIRED )
include_directories(${EIGEN3_INCLUDE_DIR})


# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_auto REQUIRED)

find_package(robot_interface REQUIRED)
find_package(mrv1a_model REQUIRED )

find_package(Boost COMPONENTS thread chrono REQUIRED)
find_package(Threads REQUIRED)

include_directories(src/)

set(required_dependencies
        "rclcpp"
        "std_msgs"
        "sensor_msgs"
        "geometry_msgs"
        "robot_interface"
        "mrv1a_model"
        )
ament_auto_find_build_dependencies(REQUIRED ${required_dependencies})


file(GLOB_RECURSE HEADER_FILES
    "src/*.h"
    "src/*.inl"
)

file(GLOB_RECURSE SOURCE_FILES
    "src/*.cpp"
)



add_executable(${PROJECT_NAME} ${SOURCE_FILES} ${HEADER_FILES})
ament_target_dependencies(${PROJECT_NAME} ${required_dependencies})
target_link_libraries(${PROJECT_NAME} usb-1.0 Threads::Threads)
install(TARGETS
        ${PROJECT_NAME}
        DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY
        launch
        DESTINATION share/${PROJECT_NAME}
        )

ament_export_dependencies(${required_dependencies})

ament_auto_package()
