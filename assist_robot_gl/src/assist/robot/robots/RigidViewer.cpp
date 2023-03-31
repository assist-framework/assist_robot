#pragma once
#include <assist/gl/visual/VisualFactory.h>
#include "RigidViewer.h"


namespace assist::robot
{
	int RigioModelMeshCLASS = assist::gl::VisualFactory::RegisterClass::add< assist::robot::RigidRobot, assist::robot::RigidViewer >();
}
