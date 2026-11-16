#include <assist/core/ObjectFactory.h>
#include <assist/robot/meshes/RigidRobotDrawer.h>

namespace assist::robot::meshes {

int RigidRobotDrawerClass = assist::core::ObjectFactory::RegisterObject()
    .add<RigidRobotDrawer>(R"(* `RigidRobotDrawer` preserves the graph component used
by historical rigid-pose robot scenes. The original visual model contained no
meshes, so this modern replacement deliberately keeps only its connected model
input.)");

} // namespace assist::robot::meshes
