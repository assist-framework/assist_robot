#pragma once

#include <assist/core/model/Base.h>
#include <assist/core/model/nodes/SimpleTaskNode.h>
#include <assist/core/components/RTScheduler.h>
#include <assist/core/model/tasks/TaskRequirements.h>
#include <assist/robot/ToolBox.h>
#include <assist/robot/RobotModel.h>
#include <assist/core/type/RigidTypes.h>
#include <vector>

namespace assist::robot::interpolation {

class TrajectoryInterpolation : public core::SimpleTaskNode
                              , public core::TaskRequirement_Connected
                              , public core::TaskInput_OnAnySignal
                              , public core::TaskInput_OnTaskValidation {
public:
    core::DataLinkIn<std::vector<Rigid3d>> d_trajectory;
    core::DataLinkOut<Rigid3d> d_interpolatedPose;
    Params<bool> p_backAndForth;

    TrajectoryInterpolation()
        : core::TaskInput_OnAnySignal(this, "scheduler","Signal running the task")
        , d_trajectory(_init("trajectory", "Target trajectory"))
        , d_interpolatedPose(_init("interpolatedPose", "Current pose interpolated along the trajectory"))
        , p_backAndForth(_init(false, "goBackAndForth", "If true, the needle will go back and forth along the trajectory"))
    {
        addRequirementsConnected({&d_trajectory, &d_interpolatedPose});
    }

protected:
    void on_any_signal() override
    {
        if (!m_initialised) {
            m_initialised = true;
            return;
        }

        unsigned size = d_trajectory.getValue().size();
        if (m_index < size && !m_ended) {
            d_interpolatedPose.setValue(d_trajectory.getValue()[m_index]);
        }

        if ((m_forward && m_index >= size - 1) || (!m_forward && m_index <= 0)) {
            if (p_backAndForth.getValue()) m_forward = !m_forward;
            else m_ended = true;
        }

        if (!m_ended) {
            if (m_forward) m_index++;
            else m_index--;
        }
    }

    void on_validation(core::TaskEvent_TaskValidation *) override {
        // Behaviour identical to signal-triggered execution
        on_any_signal();
    }

public:
    unsigned m_index = 0;
    bool m_forward = true;
    bool m_ended = false;
    bool m_initialised = false;
};

} // namespace assist::robot::interpolation
