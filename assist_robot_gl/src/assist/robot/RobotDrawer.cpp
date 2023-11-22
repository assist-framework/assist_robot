#include <assist/robot/RobotDrawer.h>
#include <assist/robot/robots/MRV1ARobot.h>
#include <assist/robot/robots/IIWARobot.h>

#include <assist/robot/robots/mrv1a.h>
#include <assist/robot/robots/iiwa.h>

#include <assist/robot/RobotViewer.h>
#include <assist/robot/robots/RigidViewer.h>

#include <assist/gl/visual/VisualFactory.h>


namespace assist::robot
{
    int RigidModelMeshCLASS = assist::gl::VisualFactory::RegisterClass::add_gl< RobotDrawer<RigidRobot,assist::robot::RigidModelMesh>, RobotViewer<RigidRobot,assist::robot::RigidModelMesh> >();
    int MRV1AModelMeshCLASS = assist::gl::VisualFactory::RegisterClass::add_gl< RobotDrawer<MRV1ARobot,assist::robot::MRVA1ModelMesh>, RobotViewer<MRV1ARobot,assist::robot::MRVA1ModelMesh> >();
    int IIWAAModelMeshCLASS = assist::gl::VisualFactory::RegisterClass::add_gl< RobotDrawer<IIWARobot,assist::robot::IIWAMeshes>, RobotViewer<IIWARobot,assist::robot::IIWAMeshes> >();

    int RigidModelDrawerCLASS = core::RegisterObject("RigidModelDrawer").add_task<RobotDrawer<RigidRobot,assist::robot::RigidModelMesh>>();
    int MRV1AModelDrawerCLASS = core::RegisterObject("MRV1AModelDrawer").add_task<RobotDrawer<MRV1ARobot,assist::robot::MRVA1ModelMesh>>();
    int IIWAAModelDrawerCLASS = core::RegisterObject("IIWAAModelDrawer").add_task<RobotDrawer<IIWARobot,assist::robot::IIWAMeshes>>();
}
