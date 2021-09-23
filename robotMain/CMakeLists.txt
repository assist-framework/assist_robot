cmake_minimum_required(VERSION 3.5)
project(robotMain)

# Default to C++17
if (NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 17)
endif ()

add_subdirectory(../robotLib "../robotLib")

file(GLOB_RECURSE SOURCE_FILES
    "src/main.cpp"
)

find_package( Eigen3 REQUIRED )
include_directories(${EIGEN3_INCLUDE_DIR})

add_executable(${PROJECT_NAME} ${SOURCE_FILES} ${HEADER_FILES})
target_link_libraries(${PROJECT_NAME} robotLib)
