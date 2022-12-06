#include <ros2/flow/ObjectFactory.h>
#include <ros2/flow/model/DataNode.h>
#include <ros2/robot/ToolBox.h>

namespace ros2::robot
{

	int RobotJointsClass = flow::RegisterObject("Joints")
			.add < flow::DataNode < Joints > > ();

}