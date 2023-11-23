#include <assist/robot/kinematics/InverseIterativeRobot.h>
#include <assist/core/ObjectFactory.h>

namespace assist::robot {

int InverseIterativeRobotClass = core::RegisterObject("InverseIterative")
.add_task<InverseIterativeRobot>();

}

