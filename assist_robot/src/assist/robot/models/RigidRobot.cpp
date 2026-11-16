#include <assist/core/ObjectFactory.h>
#include <assist/robot/models/RigidRobot.h>

namespace assist::robot::models {

int RigidRobotClass = assist::core::ObjectFactory::RegisterData()
    .add<RigidRobot>(R"(* `RigidRobot` is the modern stateless kinematic model used by
historical six-degree-of-freedom rigid-pose scenes. Its joint vector contains a
translation followed by XYZ Euler angles.)");

} // namespace assist::robot::models
