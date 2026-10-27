#include <assist/core/ObjectFactory.h>
#include <assist/core/model/nodes/DataNode.h>
#include <assist/core/type/Vec.h>
#include <assist/robot/models/UR3E_ICube_Robot.h>
#include <assist/robot/ToolBox.h>

namespace assist::robot::models {

int UR3E_ICube_ModelClass = assist::core::ObjectFactory::RegisterData()
.add<UR3E_ICube_RobotModel >  (R"(* The `UR3E_ICube_RobotModel` class represents the UR3e of ICube with the factory
     * calibration read from the robot controller (raw DH parameters, including the joint offsets).
     * Its direct model matches the TCP pose published by the robot within a few micrometers.
     *
     * It only provides the direct model: use `InverseIterativeRobot` for the inverse kinematics,
     * the closed-form solution of `UR3ERobotModel` does not apply to these parameters.)");

}
