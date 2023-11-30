#pragma once

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <assist/core/model/TaskNode.h>
#include <assist/core/type/Vec.h>
#include <assist/robot/RobotModel.h>
#include <assist/core/model/TaskPolicy.h>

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
        installTask("computeInversKinematics", std::bind(&InverseDirectRobot::inverseKinematics,this,std::placeholders::_1))
        .addRequirements(core::TaskRequirement_Connected::create({&d_inModel,&d_inPos}))
        .addInputs(core::TaskInput_OnTaskValidation::create())
        .addInputs(core::TaskInput_OnModification::create({&d_inPos}))
        ;
    }

    void inverseKinematics(core::TaskEvent *){
        RobotJoints q;
        q.resize(d_inModel.getValue().size());
        if(d_inModel.getValue().inverseModel(d_inPos.getValue(),q))
        {
            d_outJoint.setValue(q);
        }
        else
        {
            std::cerr << "Direct model could not converge" << std::endl;
        }
    }

};

}
