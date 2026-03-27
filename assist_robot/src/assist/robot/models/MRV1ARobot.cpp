#include <assist/core/ObjectFactory.h>
#include <assist/core/model/nodes/DataNode.h>
#include <assist/core/type/Vec.h>
#include <assist/robot/models/MRV1ARobot.h>
#include <assist/robot/ToolBox.h>

namespace assist::robot::models {

int MRV1ARobotModelClass = assist::core::ObjectFactory::RegisterData()
.add<MRV1ARobotModel >  (R"(* `MRV1ARobotModel` implements the inverse kinematics of the MRV1A robot.
     * Given a target end-effector pose (`Rigid`), it computes the corresponding
     * joint angles while handling geometric constraints and avoiding invalid
     * configurations. The resulting joint positions are output for motion
     * planning or control.)");

}
