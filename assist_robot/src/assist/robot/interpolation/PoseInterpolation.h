#pragma once

#include <assist/core/model/Base.h>
#include <assist/core/model/nodes/SimpleTaskNode.h>
#include <assist/core/components/RTScheduler.h>
#include <assist/core/type/RigidTypes.h>
#include <assist/core/model/tasks/TaskRequirements.h>
#include <assist/robot/ToolBox.h>
#include <assist/robot/RobotModel.h>
#include <vector>
#include <chrono>
#include <limits>

namespace assist::robot::interpolation {

class PoseInterpolation : public core::SimpleTaskNode
                        , public core::TaskRequirement_Connected
                        , public core::TaskInput_OnAnySignal
                        , public core::TaskInput_OnTaskValidation {
public:
    core::DataLinkIn<Rigid3d> d_targetPose;
    core::DataLinkIn<Rigid3d> d_currPos;
    core::DataLinkOut<Rigid3d> d_interpolatedPose;
    core::Params<double> d_distancePerSec;
    core::Params<double> d_radPerSec;

    PoseInterpolation()
        : core::TaskInput_OnAnySignal(this, "scheduler","Signal running the task")
        , d_targetPose(_init("targetPose", "Desired target pose"))
        , d_currPos(_init("currPos", "Current robot pose used for interpolation"))
        , d_interpolatedPose(_init("interpolatedPose", "Interpolated pose applied to the robot"))
        , d_distancePerSec(_init(0.1, "mPerS", "Linear interpolation speed in meters per second"))
        , d_radPerSec(_init(0.1, "radPerS", "Angular interpolation speed in radians per second"))
    {
        addRequirementsConnected({&d_targetPose, &d_interpolatedPose, &d_currPos});
        m_init = false;
    }

protected:
    void on_any_signal() override {
        if (!m_init) {
            m_lastTime = std::chrono::high_resolution_clock::now();
            m_init = true;
            return;
        }

        auto now = std::chrono::high_resolution_clock::now();
        double dt = std::chrono::duration_cast<std::chrono::microseconds>(now - m_lastTime).count() / 1'000'000.0;

        double distancePerTicks = d_distancePerSec.getValue() * dt;
        double radPerTicks      = d_radPerSec.getValue() * dt;

        m_lastTime = now;

        Rigid3d q   = d_currPos.getValue();
        Rigid3d q_t = d_targetPose.getValue();

        Vec3d dp = q_t.getCenter() - q.getCenter();
        Quat dq = q.getOrientation().inverse() * q_t.getOrientation();

        double factThe  = 1.0;
        double factPose = 1.0;

        if (distancePerTicks == 0.0) {
            dp = Vec3d(0,0,0);
        } else if (dp.norm() > std::numeric_limits<double>::epsilon()) {
            factPose = distancePerTicks / dp.norm();
            if (factPose > 1.0) factPose = 1.0;
        }

        double d_the;
        Vec3d axis;
        dq.quatToAxis(axis, d_the);

        if (radPerTicks == 0.0) {
            d_the = 0.0;
        } else if (d_the > std::numeric_limits<double>::epsilon()) {
            factThe = radPerTicks / d_the;
            if (factThe > 1.0) factThe = 1.0;
        }

        double fact = std::fmin(factPose, factThe);

        dp   *= fact;
        d_the = d_the * fact;

        dq.axisToQuat(axis, d_the);
        d_interpolatedPose.setValue(Rigid(q.getCenter() + dp, q.getOrientation() * dq));
    }

    void on_validation(core::TaskEvent_TaskValidation *) override {
        on_any_signal();
    }

private:
    bool m_init;
    std::chrono::high_resolution_clock::time_point m_lastTime;
};

} // namespace assist::robot::interpolation
