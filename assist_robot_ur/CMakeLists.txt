cmake_minimum_required(VERSION 3.10)
project(assist_robot_ur)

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
find_package(assist_robot REQUIRED)
find_package(assist_haptics REQUIRED)

# ur_client_library: found or downloaded by assist/robot/assist_robot/CMakeLists.txt (plain C++ library, no ROS)
if(NOT TARGET ur_client_library::urcl)
    file(GLOB _ASSIST_ROS_PREFIXES /opt/ros/*)
    find_package(ur_client_library REQUIRED HINTS ${COLCON_ROS_PATH} ${_ASSIST_ROS_PREFIXES})
endif()

# URScript of the External Control program, provided with the library
get_target_property(_ASSIST_URCL_TARGET ur_client_library::urcl ALIASED_TARGET)
if(_ASSIST_URCL_TARGET)
    # downloaded and built with Assist: script in its source directory
    get_target_property(_ASSIST_URCL_SOURCE_DIR ${_ASSIST_URCL_TARGET} SOURCE_DIR)
    set(UR_CLIENT_LIBRARY_SCRIPT "${_ASSIST_URCL_SOURCE_DIR}/resources/external_control.urscript")
else()
    # installed: <prefix>/lib/cmake/ur_client_library -> <prefix>/share/ur_client_library/resources
    get_filename_component(UR_CLIENT_LIBRARY_SCRIPT
        "${ur_client_library_DIR}/../../../share/ur_client_library/resources/external_control.urscript" ABSOLUTE)
endif()
if(NOT EXISTS "${UR_CLIENT_LIBRARY_SCRIPT}")
    message(WARNING "external_control.urscript not found (${UR_CLIENT_LIBRARY_SCRIPT}): set the script_file parameter of UrRobot")
endif()

add_library(${PROJECT_NAME} SHARED ${SOURCE_FILES} ${HEADER_FILES})
target_link_libraries(${PROJECT_NAME} assist_core assist_robot assist_haptics ur_client_library::urcl)
target_compile_definitions(${PROJECT_NAME} PRIVATE UR_CLIENT_LIBRARY_SCRIPT="${UR_CLIENT_LIBRARY_SCRIPT}")

# liburcl.so is not in a standard library path: keep its directory in the rpath of the installed plugin
set_target_properties(${PROJECT_NAME} PROPERTIES INSTALL_RPATH_USE_LINK_PATH TRUE)

assist_create_plugin(${PROJECT_NAME}
    description [[Universal Robots arms driven directly from Assist with ur_client_library (RTDE), without ROS]]
    auto-load [[
assist_robot
assist_core
assist_haptics
]])
