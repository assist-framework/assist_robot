add_subdirectory(ros2_robot_data)

#find_package(ros2_imgui QUIET)
#if(ros2_imgui_FOUND)
#    add_subdirectory(ros2_robot_widget)
#endif()

find_package(ros2_gl QUIET)
if(ros2_gl_FOUND)
    add_subdirectory(ros2_robot_gl)
endif()

if (${ros2_robot_TASK})
    add_subdirectory(ros2_robot_task)
endif()
