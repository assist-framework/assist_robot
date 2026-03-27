#include <assist/core/ObjectFactory.h>
#include <assist/core/model/nodes/DataNode.h>
#include <assist/core/type/Vec.h>
#include <assist/robot/models/IIWARobot.h>
#include <assist/robot/ToolBox.h>

namespace assist::robot::models {

int IIWAModelClass = assist::core::ObjectFactory::RegisterData()
.add<IIWARobotModel >  (R"(* The `IIWARobotModel` class represents the KUKA IIWA robotic manipulator
     * within the framework. It is based on the `IIWAModel` struct, which defines
     * the kinematic parameters of the robot including the number of joints (7),
     * Denavit-Hartenberg parameters (`theta`, `alpha`, `offset`, `length`), and
     * joint limits (`minValues` and `maxValues`). This model provides a compile-time
     * representation of the robot's geometry and joint constraints, and is used for
     * forward and inverse kinematics computations, motion planning, and validation
     * of joint configurations in robotic applications.)");

}
