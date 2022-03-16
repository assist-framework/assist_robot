cmake_minimum_required(VERSION 3.5)
project(ros2_robot)

set(CMAKE_CXX_STANDARD 17)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package( Eigen3 REQUIRED )
include_directories(${EIGEN3_INCLUDE_DIR})

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_auto REQUIRED)

include_directories(src/)

set(required_dependencies
        "rclcpp"
        "ros2_lib"
)
ament_auto_find_build_dependencies(REQUIRED ${required_dependencies})

file(GLOB_RECURSE HEADER_FILES
    "src/*.h"
    "src/*.inl"
)

file(GLOB_RECURSE SOURCE_FILES
    "src/*.cpp"
)

find_package(rclcpp REQUIRED)
find_package(ros2_lib REQUIRED)

add_library(${PROJECT_NAME} SHARED ${SOURCE_FILES} ${HEADER_FILES})
ament_target_dependencies(${PROJECT_NAME} ${required_dependencies})
target_link_libraries(${PROJECT_NAME} )

install(
  DIRECTORY src/
  DESTINATION src
)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT ${PROJECT_NAME}Targets
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION src
)


ament_export_dependencies(${required_dependencies})

ament_auto_package()
