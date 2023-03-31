add_subdirectory(assist_robot)

#find_package(ros2_imgui QUIET)
#if(ros2_imgui_FOUND)
#    add_subdirectory(ros2_robot_widget)
#endif()

find_package(assist_gl QUIET)
if(assist_gl_FOUND)
    add_subdirectory(assist_robot_gl)
endif()
