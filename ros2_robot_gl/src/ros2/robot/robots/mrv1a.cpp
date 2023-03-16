#pragma once

#include <ros2/flow/gl/visual/VisualFactory.h>
#include <ros2/robot/robots/mrv1a.h>
#include <ros2/robot/MRV1ARobot.h>
#include <ros2/robot/RobotViewer.h>

namespace ros2::robot
{
 	int MRVA1ModelMeshCLASS = ros2::flow::gl::VisualFactory::RegisterClass::add< ros2::robot::MRV1ARobot, ros2::robot::RobotViewer<ros2::robot::MRV1ARobot,ros2::robot::MRVA1ModelMesh> >();
}
