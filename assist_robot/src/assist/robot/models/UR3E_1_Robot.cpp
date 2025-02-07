#include <assist/core/ObjectFactory.h>
#include <assist/core/model/nodes/DataNode.h>
#include <assist/core/type/Vec.h>
#include <assist/robot/models/UR3E_1_Robot.h>
#include <assist/robot/ToolBox.h>

namespace assist::robot::models {

int UR3E_1_ModelClass = assist::core::RegisterObject("UR3E_1_Model")
.add_data<UR3E_1_RobotModel >  ();

}
