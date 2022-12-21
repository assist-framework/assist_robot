 

add_subdirectory(ros2_robot_data)
add_subdirectory(ros2_robot_task)
add_subdirectory(ros2_robot_gl)

if (NOT DEFINED BUILD_FLOW_GL OR ${BUILD_FLOW_GL})
    add_subdirectory(ros2_robot_gl)
endif()
