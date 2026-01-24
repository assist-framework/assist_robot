#pragma once

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <assist/core/model/nodes/SimpleTaskNode.h>
#include <assist/core/model/tasks/TaskRequirements.h>
#include <assist/core/type/Vec.h>
#include <assist/robot/RobotModel.h>
#include <iostream>

namespace assist::robot::kinematics {

class InverseDirectRobot : public core::SimpleTaskNode
                         , public core::TaskRequirement_Connected
                         , public core::TaskInput_OnModification
                         , public core::TaskInput_OnTaskValidation {
public:

    DataLinkIn<InversibleRobot> d_inModel;
    DataLinkIn<Rigid> d_inPos;
    DataLinkIn<RobotJoints> d_currentJoints;
    DataOut<RobotJoints> d_outJoint;

    InverseDirectRobot()
        : d_inModel(_init("model", "Robot model used for inverse kinematics"))
        , d_inPos(_init("targetPos", "Desired end-effector target pose"))
        , d_currentJoints(_init("currentJoints", "Current robot joint configuration"))
        , d_outJoint(_init("outJoint", "Computed joint configuration solving IK"))
    {
        addRequirementsConnected({&d_inModel, &d_inPos});
        addInputModification({&d_inPos});
    }

protected:

    void solve() {
        RobotJoints q;
        q.resize(d_inModel.getValue().size());

        if (d_currentJoints.isConnected() &&
            d_currentJoints.getValue().size() == d_inModel.getValue().size())
        {
            for (unsigned i = 0; i < d_inModel.getValue().size(); i++)
                q[i] = d_currentJoints.getValue()[i];
        } else {
            for (unsigned i = 0; i < d_inModel.getValue().size(); i++)
                q[i] = 0;
        }

        if (d_inModel.getValue().inverseModel(d_inPos.getValue(), q)) {
            d_outJoint.setValue(q);
        } else {
            std::cerr << "Direct model could not converge" << std::endl;
        }
    }

    void on_modification(core::TaskEvent_Modification *) override {
        solve();
    }

    void on_validation(core::TaskEvent_TaskValidation *) override {
        solve();
    }
};

}
