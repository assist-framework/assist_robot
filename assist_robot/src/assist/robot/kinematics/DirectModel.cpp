#include <assist/robot/kinematics/DirectModel.h>
#include <assist/core/ObjectFactory.h>

namespace assist::robot::kinematics {

int DirectModelClass = core::ObjectFactory::RegisterObject()
.add<DirectModel>(R"(* The `DirectModel` component computes the forward kinematics of a robotic manipulator.
     * It takes the current joint positions and the robot model as inputs, calculates the
     * resulting end-effector pose, normalizes the orientation, and outputs the pose for
     * downstream processing within the task graph.)"
);

}
