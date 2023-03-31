#include <assist/core/ObjectFactory.h>
#include <assist/core/model/DataNode.h>
#include <assist/core/type/Vec.h>
#include <assist/robot/data/MRV1ARobot.h>
#include <assist/robot/ToolBox.h>

namespace assist::robot
{

//	typedef  TRobotInterface< RigidKinematicModel> RigidRobot;

	int MRV1ARobotClass = assist::core::RegisterObject("MRV1ARobot")
			.add < assist::core::DataNode < MRV1ARobot > > ();
}