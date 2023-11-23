#include <assist/robot/kinematics/InverseDirectRobot.h>
#include <assist/core/ObjectFactory.h>

namespace assist::robot::kinematics {

int InverseDirectRobotClass = core::RegisterObject("InverseIterative")
.add_task<InverseDirectRobot>();

}

