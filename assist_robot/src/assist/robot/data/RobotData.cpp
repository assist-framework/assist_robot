#include <assist/core/ObjectFactory.h>
#include <assist/core/model/DataNode.h>
#include <assist/robot/ToolBox.h>

namespace assist::robot
{

	int RobotJointsClass = core::RegisterObject("Joints")
			.add < core::DataNode < Joints > > ();

}