cmake_minimum_required(VERSION 3.5)
project(ros2_robot_gui)

# Default to C++17
if (NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 17)
endif ()

if (CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif ()

find_package( Eigen3 REQUIRED )
include_directories(${EIGEN3_INCLUDE_DIR})

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_auto REQUIRED)

set(required_dependencies
        "rclcpp"
        "std_msgs"
        "sensor_msgs"
        "geometry_msgs"
        )
ament_auto_find_build_dependencies(REQUIRED ${required_dependencies})


file(GLOB_RECURSE HEADER_FILES
    "include/*.h"
    "include/*.inl"
)

file(GLOB_RECURSE SOURCE_FILES
    "include/*.cpp"
)

#find_package(SofaFramework REQUIRED)

find_package(Boost COMPONENTS thread chrono REQUIRED)
find_package(Threads REQUIRED)

include_directories(include/)

add_library(${PROJECT_NAME} SHARED ${SOURCE_FILES} ${HEADER_FILES})
#target_include_directories(${PROJECT_NAME} INTERFACE
#        "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
#        "$<INSTALL_INTERFACE:include>"
#        )
#target_link_libraries(${PROJECT_NAME} INTERFACE SofaFramework Threads::Threads ${Boost_LIBRARIES})
#ament_export_targets(${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_target_dependencies(${PROJECT_NAME} rclcpp std_msgs geometry_msgs sensor_msgs)
target_link_libraries(${PROJECT_NAME} glut GL GLU GLEW Threads::Threads ${Boost_LIBRARIES})

install(
  DIRECTORY include/
  DESTINATION include
)

install(TARGETS ${PROJECT_NAME}
        EXPORT "export_${PROJECT_NAME}"
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin
        INCLUDES DESTINATION include
        )

ament_export_dependencies(${required_dependencies})
ament_export_libraries(${PROJECT_NAME})

ament_auto_package()
