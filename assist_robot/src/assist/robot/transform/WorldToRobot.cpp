#include <assist/robot/transform/WorldToRobot.h>
#include <assist/core/ObjectFactory.h>

namespace assist::robot::transform {

int WorldToRobotClass = assist::core::RegisterObject("WorldToRobot")
.add_task<WorldToRobot >  ();

}
