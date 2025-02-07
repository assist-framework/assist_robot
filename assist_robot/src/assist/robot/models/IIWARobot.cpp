#include <assist/core/ObjectFactory.h>
#include <assist/core/model/nodes/DataNode.h>
#include <assist/core/type/Vec.h>
#include <assist/robot/models/IIWARobot.h>
#include <assist/robot/ToolBox.h>

namespace assist::robot::models {

int IIWAModelClass = assist::core::RegisterObject("IIWAModel")
.add_data<IIWARobotModel >  ();

}
