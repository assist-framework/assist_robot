#include <assist/core/ObjectFactory.h>
#include <assist/core/model/nodes/DataNode.h>
#include <assist/core/type/Vec.h>
#include <assist/robot/models/UR3ERobot.h>
#include <assist/robot/ToolBox.h>

namespace assist::robot::models {

int UR3EModelClass = assist::core::RegisterObject("UR3EModel")
.add_data<UR3ERobotModel >  ();

}
