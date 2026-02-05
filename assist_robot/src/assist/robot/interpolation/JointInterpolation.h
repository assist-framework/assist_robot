#pragma once

#include <assist/core/components/RTScheduler.h>
#include <assist/core/model/nodes/SimpleTaskNode.h>
#include <assist/robot/ToolBox.h>
#include <assist/robot/RobotModel.h>
#include <assist/core/model/tasks/TaskRequirements.h>
#include <Eigen/Dense>
#include <limits>
#include <cmath>

namespace assist::robot::interpolation {

class JointInterpolation : public core::SimpleTaskNode
                         , public core::TaskRequirement_Connected
                         , public core::TaskInput_OnAnySignal
                         , public core::TaskInput_OnTaskValidation {
public:
    core::Params<double> d_radPerTicks;
    core::Params<bool> d_impactAllJoints;

    core::DataLinkIn<RobotJoints> d_currJoints;
    core::DataLinkIn<RobotJoints> d_targetJoints;
    core::DataLinkIn<RobotModel> d_model;
    core::DataOut<RobotJoints> d_interpolatedJoints;

    JointInterpolation()
        : core::TaskInput_OnAnySignal(this, "scheduler","Signal running the task")
        , d_radPerTicks(_init(0.1, "radPerTicks", "Norm of the dq made for each tick"))
        , d_impactAllJoints(_init(true, "impactAllJoints", "Impact all joints flag"))
        , d_currJoints(_init("currJoints", "Current joint positions"))
        , d_targetJoints(_init("targetJoints", "Target joint positions"))
        , d_model(_init("model", "Robot model reference"))
        , d_interpolatedJoints(_init("interpolatedJoints", "Interpolated joint positions"))
    {
        addRequirementsConnected({&d_currJoints, &d_targetJoints, &d_model});
    }

protected:

    void on_any_signal() override {
        executeTask();
    }

    void on_validation(core::TaskEvent_TaskValidation *) override {
        executeTask();
    }

private:
    void executeTask() {
        RobotJoints & out = d_interpolatedJoints.beginEdit();
        Eigen::VectorXd q, q_t;
        q.resize(d_model.getValue().size());
        q_t.resize(d_model.getValue().size());

        if (d_targetJoints.getValue().size() == d_model.getValue().size() &&
            d_currJoints.getValue().size() == d_model.getValue().size())
        {
            q   = d_currJoints.getValue();
            q_t = d_targetJoints.getValue();
        } else {
            out = RobotJoints(q_t);
            d_interpolatedJoints.endEdit();
            return;
        }

        if (q_t.size() != d_currJoints.getValue().size()) return;

        Eigen::VectorXd dq = q_t - q;
        double minFact = 1.0;

        for (int i = 0; i < q.size(); i++) {
            double min_2PI, max_2PI;
            std::tie(min_2PI, max_2PI) = d_model.getValue().getJointLimit(i);

            q_t[i] = fmax(q_t[i], min_2PI);
            q_t[i] = fmin(q_t[i], max_2PI);
            dq[i] = q_t[i] - q[i];

            if (std::abs(dq[i]) > std::numeric_limits<double>::epsilon()) {
                double fact = d_radPerTicks.getValue() / std::abs(dq[i]);
                if (d_impactAllJoints.getValue())
                    minFact = fmin(minFact, std::min(1.0, fact));
                else
                    dq[i] *= fact;
            }
        }

        out = RobotJoints(q + dq * minFact);
        d_interpolatedJoints.endEdit();
    }
};

} // namespace assist::robot::interpolation
