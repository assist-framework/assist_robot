cmake_minimum_required(VERSION 3.10)
project(mrv1a_model)

# Default to C++17
#if (NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 17)
#endif ()

if (CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif ()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_auto REQUIRED)

find_package(robot_interface REQUIRED)




set(required_dependencies
        "rclcpp"
        "robot_interface"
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

add_library(${PROJECT_NAME} ${SOURCE_FILES} ${HEADER_FILES})

target_include_directories(${PROJECT_NAME} PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>"
    "$<INSTALL_INTERFACE:src>"
)

ament_target_dependencies(${PROJECT_NAME} ${required_dependencies})
ament_export_targets(${PROJECT_NAME}Targets HAS_LIBRARY_TARGET)
ament_export_dependencies(${required_dependencies})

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

ament_auto_package()
