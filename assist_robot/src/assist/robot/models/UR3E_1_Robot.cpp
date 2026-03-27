#include <assist/core/ObjectFactory.h>
#include <assist/core/model/nodes/DataNode.h>
#include <assist/core/type/Vec.h>
#include <assist/robot/models/UR3E_1_Robot.h>
#include <assist/robot/ToolBox.h>

namespace assist::robot::models {

int UR3E_1_ModelClass = assist::core::ObjectFactory::RegisterData()
.add<UR3E_1_RobotModel >  (R"(* The `UR3E_1_RobotModel` class represents the UR3E robotic manipulator
     * and provides an implementation of the inverse kinematics model for the robot.
     * Given a desired end-effector pose (`Rigid`), the `inverseModel` method computes
     * feasible joint configurations (`RobotJoints`) that achieve the target pose,
     * respecting kinematic constraints and joint limits.
     *
     * Multiple inverse kinematics solutions are computed for different arm configurations
     * (elbow up/down, wrist orientations), and the solution closest to the previous
     * joint configuration is selected. Additionally, solutions that violate a defined
     * workspace plane are filtered out to prevent collisions or invalid poses.
     *
     * This model is designed for real-time control, motion planning, and simulation
     * of the UR3E robot in various robotics frameworks.)");

}
