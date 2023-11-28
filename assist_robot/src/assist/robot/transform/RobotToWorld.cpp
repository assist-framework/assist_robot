#include <assist/robot/transform/RobotToWorld.h>
#include <assist/core/ObjectFactory.h>

namespace assist::robot::transform {

int RobotToWorldClass = assist::core::RegisterObject("RobotToWorld")
.add_task<RobotToWorld >  ();

}
