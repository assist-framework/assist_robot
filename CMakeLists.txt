 

add_subdirectory(ros2_robot)

if (NOT DEFINED BUILD_FLOW_GL OR ${BUILD_FLOW_GL})
    add_subdirectory(ros2_robot_gl)
endif()
