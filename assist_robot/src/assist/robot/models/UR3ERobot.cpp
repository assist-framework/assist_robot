#include <assist/core/ObjectFactory.h>
#include <assist/core/model/nodes/DataNode.h>
#include <assist/core/type/Vec.h>
#include <assist/robot/models/UR3ERobot.h>
#include <assist/robot/ToolBox.h>

namespace assist::robot::models {

int UR3EModelClass = assist::core::ObjectFactory::RegisterData()
.add<UR3ERobotModel >  (R"(* The `UR3ERobotModel` component implements the inverse kinematics for a UR3E
     * robotic manipulator. Given a desired end-effector pose (`Rigid`), it computes
     * the corresponding joint angles (`RobotJoints`) by evaluating multiple IK
     * solutions. The algorithm considers different configurations of the arm (elbow
     * up/down, wrist orientation) and applies joint limits as well as a floor plane
     * constraint. Among all valid solutions, the one minimizing deviation from a
     * previous joint configuration is selected. This allows for smooth and feasible
     * motion planning in real-time control tasks.)");

}
