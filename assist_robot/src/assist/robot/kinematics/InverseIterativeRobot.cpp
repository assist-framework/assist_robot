#include <assist/robot/kinematics/InverseIterativeRobot.h>
#include <assist/core/ObjectFactory.h>

namespace assist::robot::kinematics {

int InverseIterativeRobotClass = core::RegisterObject("InverseIterative")
.add_task<InverseIterativeRobot>();

}

