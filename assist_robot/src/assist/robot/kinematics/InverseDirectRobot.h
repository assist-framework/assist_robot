#pragma once

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <assist/core/model/nodes/SimpleTaskNode.h>
#include <assist/core/model/tasks/TaskRequirements.h>
#include <assist/core/type/Vec.h>
#include <assist/robot/RobotModel.h>
#include <assist/robot/kinematics/IkSolver.h>
#include <iostream>

namespace assist::robot::kinematics {

class InverseDirectRobot : public core::SimpleTaskNode
                         , public core::TaskRequirement_Connected
                         , public core::TaskInput_OnModification
                         , public core::TaskInput_OnTaskValidation {
public:

    DataLinkIn<RobotModel> d_inModel;
    DataLinkIn<Rigid> d_inPos;
    DataLinkIn<std::vector<double>> d_currentJoints;
    DataOut<std::vector<double>> d_outJoint;
    DataOut<RobotJoints> d_outRobotJoints;
    Params<core::ListOption<std::string>> p_ikMethod;

    InverseDirectRobot()
        : d_inModel(_init("model", "Robot model used for inverse kinematics"))
        , d_inPos(_init("targetPos", "Desired end-effector target pose"))
        , d_currentJoints(_init("currentJoints", "Current robot joint configuration"))
        , d_outJoint(_init("outJoint", "Computed joint configuration solving IK"))
        , d_outRobotJoints(_init("outRobotJoints", "The same IK joint configuration in RobotJoints order"))
        , p_ikMethod(_init("ik_method", "Method of inverse kinematics, among the ones of the model. The first one is its default"))
    {
        addRequirementsConnected({&d_inModel, &d_inPos});
        d_inModel.addConnectionCallback(core::make_trampoline<&InverseDirectRobot::on_model_connection>(this));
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

        if (m_ik.solve(p_ikMethod.getValue().toString(), d_inModel.getValue(), d_inPos.getValue(), q)) {
            d_outJoint.setValue(std::vector<double>(q.data(), q.data() + q.size()));
            d_outRobotJoints.setValue(q);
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

private:
    ik::IkMethodChoice m_ik;

    void on_model_connection(core::TaskEvent_Connection *) {
        ik::setIkChoices(p_ikMethod.beginEdit(), d_inModel.getValue());
        p_ikMethod.endEdit();
    }
};

}
