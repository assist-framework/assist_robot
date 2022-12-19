#include <ros2/flow/ObjectFactory.h>
#include <ros2/flow/model/DataNode.h>
#include <ros2/flow/type/Vec.h>
#include <ros2/robot/MRV1ARobot.h>
#include <ros2/robot/ToolBox.h>

namespace ros2::robot
{

//	typedef  TRobotInterface< RigidKinematicModel> RigidRobot;

	int MRV1ARobotClass = ros2::flow::RegisterObject("MRV1ARobot")
			.add < ros2::flow::DataNode < MRV1ARobot > > ();
}