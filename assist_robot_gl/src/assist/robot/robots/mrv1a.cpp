#pragma once

#include <assist/gl/visual/VisualFactory.h>
#include <assist/robot/robots/mrv1a.h>
#include <assist/robot/data/MRV1ARobot.h>
#include <assist/robot/RobotViewer.h>

namespace assist::robot
{
 	int MRVA1ModelMeshCLASS = assist::gl::VisualFactory::RegisterClass::add< assist::robot::MRV1ARobot, assist::robot::RobotViewer<assist::robot::MRV1ARobot,assist::robot::MRVA1ModelMesh> >();
}
