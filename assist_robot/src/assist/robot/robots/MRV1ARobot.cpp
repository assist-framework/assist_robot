#include <assist/core/ObjectFactory.h>
#include <assist/core/model/DataNode.h>
#include <assist/core/type/Vec.h>
#include <assist/robot/robots/MRV1ARobot.h>
#include <assist/robot/ToolBox.h>

namespace assist::robot::robots {

int MRV1ARobotModelClass = assist::core::RegisterObject("MRV1ARobotModel")
.add_data<MRV1ARobotModel >  ();

}
