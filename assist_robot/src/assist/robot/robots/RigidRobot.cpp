#include <assist/core/ObjectFactory.h>
#include <assist/core/model/DataNode.h>
#include <assist/core/type/Vec.h>
#include <assist/robot/robots/RigidRobot.h>
#include <assist/robot/ToolBox.h>

namespace assist::robot
{

//	typedef  TRobotInterface< RigidKinematicModel> RigidRobot;

	int RigidRobotClass = assist::core::RegisterObject("RigidRobot")
			.add_data< RigidRobot  > ();
}
