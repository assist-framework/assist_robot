#include <assist/robot/meshes/RobotDrawer.h>

namespace assist::robot::meshes {

int RobotDrawerCLASS = core::ObjectFactory::RegisterObject()
.add<RobotDrawer>(R"(* The `RobotDrawer` component manages a robot's mesh visualization.
     It maintains input links for the robot model, joint angles, meshes, and transformations.
     Mesh positions and triangle data are initialized upon task validation, updated automatically
     when joint angles or transforms change, and cleared upon task invalidation.
     Input modification events on `d_joints` and `d_transform` trigger mesh updates, ensuring
     live synchronization between robot state and visualization. *)"
);

}
