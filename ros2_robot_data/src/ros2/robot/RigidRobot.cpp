#include <ros2/flow/ObjectFactory.h>
#include <ros2/flow/model/DataNode.h>
#include <ros2/flow/type/Vec.h>
#include <ros2/robot/RigidRobot.h>
#include <ros2/robot/ToolBox.h>

namespace ros2::robot
{

//	typedef  TRobotInterface< RigidKinematicModel> RigidRobot;

	int RigidRobotClass = ros2::flow::RegisterObject("RigidRobot")
			.add < ros2::flow::DataNode < RigidRobot > > ();
}