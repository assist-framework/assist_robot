#include <assist/robot/kinematics/InverseDirectRobot.h>
#include <assist/core/ObjectFactory.h>

namespace assist::robot::kinematics {

int InverseDirectRobotClass = core::ObjectFactory::RegisterObject()
.add<InverseDirectRobot>(R"(* The `InverseDirectRobot` component performs inverse kinematics on a robot model.
   * Whenever the target pose is modified or the task validates, it computes a joint
   * configuration that matches the desired end-effector pose. If current joints are
   * available, they are used as an initial guess; otherwise the solver starts from
   * zero. The resulting joint configuration is output for downstream processing.)"
);

}

