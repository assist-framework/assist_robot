#pragma once


#include <assist/core/model/Base.h>
#include <assist/core/model/nodes/TaskNode.h>
#include <assist/core/components/RTScheduler.h>
#include <assist/robot/ToolBox.h>
#include <assist/robot/RobotModel.h>
#include <assist/core/model/TaskPolicy.h>
#include <assist/core/type/RigidTypes.h>



namespace assist::robot::interpolation {

class TrajectoryInterpolation : public core::TaskNode {
public:

    SignalIn<core::RTEvent> d_signal;
    core::DataLinkIn<std::vector<Rigid3d>> d_trajectory;
	core::DataLinkOut<Rigid3d> d_interpolatedPose;
    Params<bool> p_backAndForth;

    TrajectoryInterpolation()
    : d_signal(initSignal(&d_signal, "scheduler", "Scheduler"))
    , d_trajectory(initLink(&d_trajectory, "trajectory", "Target trajectory"))
    , d_interpolatedPose(initLink(&d_interpolatedPose, "interpolatedPose", "Current joint inputed in the robot"))
    , p_backAndForth(initParams(&p_backAndForth,false, "goBackAndForth", "the needle will go back and forth along the trajectory"))
    {
        installTask("execute", std::bind(&TrajectoryInterpolation::execute,this,std::placeholders::_1))
        .addRequirements(core::TaskRequirement_Connected::create({&d_trajectory,&d_interpolatedPose}))
        .addInputs(core::TaskInput_OnSignal::create({&d_signal}))
        .addInputs(core::TaskInput_OnTaskValidation::create())
        ;

    }

    virtual void execute(core::TaskEvent *)
	{
        if(!m_initialised) {
            m_initialised = true;
            return;
        }

        unsigned size = d_trajectory.getValue().size();
        if(m_index <size && !m_ended)
        {
            d_interpolatedPose.setValue(d_trajectory.getValue()[m_index]);
        }

        if ((m_forward && m_index >= size-1)||(!m_forward && m_index <= 0))
        {
            if (p_backAndForth.getValue()) m_forward = !m_forward;
            else m_ended = true;
        }

        if(!m_ended)
        {
            if(m_forward) m_index++;
            else m_index--;
        }



	}

    unsigned m_index = 0;
    bool m_forward = true;
    bool m_ended = false;
    bool m_initialised = false;

};

}
