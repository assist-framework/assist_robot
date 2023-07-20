#pragma once
#include <assist/robot/RobotDrawer.h>
#include <assist/robot/data/MRV1ARobot.h>
#include <assist/robot/data/IIWARobot.h>

#include <assist/robot/robots/mrv1a.h>
#include <assist/robot/robots/iiwa.h>

#include <assist/robot/RobotViewer.h>
#include <assist/robot/robots/RigidViewer.h>

#include <assist/gl/visual/VisualFactory.h>


namespace assist::robot
{
    int RigidModelMeshCLASS = assist::gl::VisualFactory::RegisterClass::add_gl< RobotDrawer<RigidRobot>, assist::robot::RigidViewer >();
    int MRV1AModelMeshCLASS = assist::gl::VisualFactory::RegisterClass::add_gl< RobotDrawer<MRV1ARobot>,RobotViewer<assist::robot::MRV1ARobot,assist::robot::MRVA1ModelMesh> >();
    int IIWAAModelMeshCLASS = assist::gl::VisualFactory::RegisterClass::add_gl< RobotDrawer<IIWARobot>,RobotViewer<assist::robot::IIWARobot,assist::robot::IIWAMeshes> >();

    int RigidModelDrawerCLASS = core::RegisterObject("RigidModelDrawer").add_task<RobotDrawer<RigidRobot>>();
    int MRV1AModelDrawerCLASS = core::RegisterObject("MRV1AModelDrawer").add_task<RobotDrawer<MRV1ARobot>>();
    int IIWAAModelDrawerCLASS = core::RegisterObject("IIWAAModelDrawer").add_task<RobotDrawer<IIWARobot>>();
}
