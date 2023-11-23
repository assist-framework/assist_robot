#include <assist/robot/kinematics/InverseDirectRobot.h>
#include <assist/core/ObjectFactory.h>

namespace assist::robot {

int InverseDirectRobotClass = core::RegisterObject("InverseIterative")
.add_task<InverseDirectRobot>();

}

