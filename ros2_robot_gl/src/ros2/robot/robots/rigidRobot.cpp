#pragma once
#include <ros2/flow/gl/VisualFactory.h>
#include "rigidRobot.h"


namespace ros2::robot
{
	int RigioModelMeshCLASS = ros2::flow::gl::VisualFactory::RegisterClass::add< ros2::robot::RigidRobot, ros2::robot::RigidViewer >();
}
