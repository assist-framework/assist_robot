#pragma once

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <assist/core/model/TaskNode.h>
#include <assist/core/type/Vec.h>
#include <assist/robot/RobotModel.h>

namespace assist::robot::kinematics {

class InverseDirectRobot : public core::TaskNode {
public:

    DataLinkIn<InversibleRobot> d_inModel;
    DataLinkIn<Rigid> d_inPos;

    DataOut<RobotJoints> d_outJoint;

    InverseDirectRobot()
    : d_inModel(initLink(&d_inModel, "model", "Link to the model"))
    , d_inPos(initLink(&d_inPos, "targetPos", "Input target position"))

    , d_outJoint(initData(&d_outJoint, "outJoint", "Joint Dofs")) {

    }

};

}
