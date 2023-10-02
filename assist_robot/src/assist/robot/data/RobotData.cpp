#include <assist/core/ObjectFactory.h>
#include <assist/robot/ToolBox.h>
#include <assist/core/model/DataNode.h>

namespace assist::robot
{

int RobotJointsClass = core::RegisterObject("Joints")
.add_data < Joints > ();

}
