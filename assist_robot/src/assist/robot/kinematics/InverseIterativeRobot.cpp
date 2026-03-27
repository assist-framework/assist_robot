#include <assist/robot/kinematics/InverseIterativeRobot.h>
#include <assist/core/ObjectFactory.h>

namespace assist::robot::kinematics {

int InverseIterativeRobotClass = core::ObjectFactory::RegisterObject()
.add<InverseIterativeRobot>(R"(* The `InverseIterativeRobot` component computes the inverse kinematics for a robotic manipulator
     * using an iterative method. It takes the desired end-effector pose and optional initial joint positions,
     * iteratively refines joint angles to reach the target pose within specified translation and rotation tolerances,
     * and outputs the resulting joint configuration. This node allows integration of inverse kinematics
     * calculations within the task graph for real-time control or planning.)"
);

}

