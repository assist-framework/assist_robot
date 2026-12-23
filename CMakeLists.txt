add_assist_plugin(robot/assist_robot/assist_robot)
add_assist_plugin(robot/assist_robot/assist_robot_gl)
add_assist_plugin(robot/assist_robot/assist_robot_imgui)

# ============================================================
# Universal Robots driver: plugins assist_robot_ur and assist_robot_ur_imgui, based on ur_client_library 2.15 or newer
# (plain C++ library, ROS is not needed):
# - an installed version is used if it is recent enough (ROS 2 package of any distribution, or built from sources);
# - otherwise the library is downloaded from GitHub and built with Assist, nothing has to be installed.
# ============================================================
set(ASSIST_UR_CLIENT_LIBRARY_TAG "2.15.2" CACHE STRING "Version of ur_client_library downloaded if no recent version is installed")
option(ASSIST_UR_CLIENT_LIBRARY_DOWNLOAD "Download and build ur_client_library if no recent version is installed" ON)
option(ASSIST_UR_CLIENT_LIBRARY_FORCE_DOWNLOAD "Always use the downloaded ur_client_library, even if one is installed" OFF)
option(ASSIST_UR_CLIENT_LIBRARY_EXAMPLES "Keep the examples of the downloaded ur_client_library as build targets" OFF)

file(GLOB _ASSIST_ROS_PREFIXES /opt/ros/*)
if(NOT ASSIST_UR_CLIENT_LIBRARY_FORCE_DOWNLOAD)
    # recent enough = provides the dashboard commands with response (used by UrRobot)
    find_file(_ASSIST_URCL_DASHBOARD_H ur_client_library/ur/dashboard_client.h
              HINTS ${COLCON_ROS_PATH} ${_ASSIST_ROS_PREFIXES} PATH_SUFFIXES include NO_CACHE)
    if(_ASSIST_URCL_DASHBOARD_H)
        file(STRINGS "${_ASSIST_URCL_DASHBOARD_H}" _ASSIST_URCL_RECENT REGEX "commandPlayWithResponse")
        if(_ASSIST_URCL_RECENT)
            find_package(ur_client_library QUIET HINTS ${COLCON_ROS_PATH} ${_ASSIST_ROS_PREFIXES})
        else()
            message(STATUS "ur_client_library installed but too old (${_ASSIST_URCL_DASHBOARD_H}), 2.15 or newer is needed")
        endif()
    endif()
endif()

if(NOT TARGET ur_client_library::urcl AND ASSIST_UR_CLIENT_LIBRARY_DOWNLOAD)
    message(STATUS "ur_client_library ${ASSIST_UR_CLIENT_LIBRARY_TAG}: downloaded and built with Assist")
    include(FetchContent)
    # ur_client_library is generated external content owned by the ur_driver
    # exlib.  Keep its checkout local to that wrapper instead of exposing it
    # under the super-project build/_deps tree.  Separate build-tree names keep
    # incompatible Qt Creator kits/configurations isolated.
    get_filename_component(_ASSIST_UR_BUILD_TREE_NAME "${CMAKE_BINARY_DIR}" NAME)
    if(NOT _ASSIST_UR_BUILD_TREE_NAME)
        set(_ASSIST_UR_BUILD_TREE_NAME "default")
    endif()
    set(_ASSIST_UR_FETCHCONTENT_BASE_DIR
        "${CMAKE_SOURCE_DIR}/assist/extlibs/ur_driver/_deps/${_ASSIST_UR_BUILD_TREE_NAME}")
    set(FETCHCONTENT_BASE_DIR "${_ASSIST_UR_FETCHCONTENT_BASE_DIR}")
    # static library inside the plugin: nothing to install or to find at run time
    set(_ASSIST_SAVED_BUILD_SHARED_LIBS "${BUILD_SHARED_LIBS}")
    set(_ASSIST_SAVED_PIC "${CMAKE_POSITION_INDEPENDENT_CODE}")
    set(BUILD_SHARED_LIBS OFF)
    set(CMAKE_POSITION_INDEPENDENT_CODE ON)
    FetchContent_Declare(ur_client_library
        GIT_REPOSITORY https://github.com/UniversalRobots/Universal_Robots_Client_Library.git
        GIT_TAG        ${ASSIST_UR_CLIENT_LIBRARY_TAG}
        GIT_SHALLOW    TRUE
        # its examples are always added (no option upstream): removed unless ASSIST_UR_CLIENT_LIBRARY_EXAMPLES
        PATCH_COMMAND  ${CMAKE_COMMAND} -DFILE=<SOURCE_DIR>/CMakeLists.txt
                       -DKEEP_EXAMPLES=${ASSIST_UR_CLIENT_LIBRARY_EXAMPLES}
                       -P ${CMAKE_CURRENT_LIST_DIR}/cmake/UrClientLibraryExamples.cmake
        EXCLUDE_FROM_ALL)
    FetchContent_MakeAvailable(ur_client_library)
    unset(FETCHCONTENT_BASE_DIR)
    unset(_ASSIST_UR_FETCHCONTENT_BASE_DIR)
    unset(_ASSIST_UR_BUILD_TREE_NAME)
    set(BUILD_SHARED_LIBS "${_ASSIST_SAVED_BUILD_SHARED_LIBS}")
    set(CMAKE_POSITION_INDEPENDENT_CODE "${_ASSIST_SAVED_PIC}")
endif()

if(TARGET ur_client_library::urcl)
    add_assist_plugin(robot/assist_robot/assist_robot_ur)
    add_assist_plugin(robot/assist_robot/assist_robot_ur_imgui)
    add_assist_plugin(robot/assist_robot/assist_robot_ur_gl)
else()
    message(STATUS "ur_client_library not available: assist_robot_ur, assist_robot_ur_imgui and assist_robot_ur_gl are not built")
endif()
