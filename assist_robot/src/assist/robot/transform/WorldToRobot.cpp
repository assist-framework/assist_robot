#include <assist/robot/transform/WorldToRobot.h>
#include <assist/core/ObjectFactory.h>

namespace assist::robot::transform {

int WorldToRobotClass = assist::core::ObjectFactory::RegisterObject()
.add<WorldToRobot >  (R"(* The `WorldToRobot` component transforms a pose from the world coordinate frame
     * into the robot's local coordinate frame. It takes a world-frame position and
     * a transformation object, computes the inverse transformation, and outputs the
     * pose in the robot frame for downstream kinematic calculations.)"
);

}
