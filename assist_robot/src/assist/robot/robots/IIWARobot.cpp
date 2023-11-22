#include <assist/core/ObjectFactory.h>
#include <assist/core/model/DataNode.h>
#include <assist/core/type/Vec.h>
#include <assist/robot/robots/IIWARobot.h>
#include <assist/robot/ToolBox.h>

namespace assist::robot
{

//	typedef  TRobotInterface< RigidKinematicModel> RigidRobot;

int IIWARobotClass = assist::core::RegisterObject("IIWARobot")
.add_data<IIWARobot >  ();


int IIWAModelClass = assist::core::RegisterObject("IIWAModel")
.add_data<IIWARobotModel >  ();

}
