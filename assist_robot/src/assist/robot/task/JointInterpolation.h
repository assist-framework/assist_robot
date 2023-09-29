#pragma once


#include <assist/core/model/Base.h>
#include <assist/core/model/TaskNode.h>
#include <assist/core/components/RTScheduler.h>
#include <assist/robot/ToolBox.h>
#include <assist/robot/data/RobotInterface.h>
#include <assist/robot/data/RigidRobot.h>
#include <assist/core/model/TaskPolicy.h>



namespace assist::robot {

class JointInterpolation : public core::TaskNode {
public:

	core::DataLinkIn<core::DataRTScheduler> d_scheduler;
	core::DataLinkIn<Joints> d_targetJoints;
	core::DataLinkOut<Joints> d_interpolatedJoints;
	core::DataLinkInOut<RobotInterface> d_robot;
	core::Params<double> d_radPerTicks;
	core::Params<bool> d_impactAllJoints;


    JointInterpolation()
    : d_scheduler(initLink(&d_scheduler, "scheduler", "Scheduler"))
    , d_targetJoints(initLink(&d_targetJoints, "targetJoints", "Target Joints"))
    , d_interpolatedJoints(initLink(&d_interpolatedJoints, "interpolatedJoints", "Curretn joint inputed in the robot"))
    , d_robot(initLink(&d_robot, "robot", "Robot on which the joint interpolation is made"))
    , d_radPerTicks(initParams(&d_radPerTicks, 0.1, "radPerTicks", "Norm of the dq made for each tick"))
    , d_impactAllJoints(initParams(&d_impactAllJoints,true, "impactAllJoints", "Norm of the dq made for each tick"))
	{
        installTask("execute", std::bind(&JointInterpolation::execute,this,std::placeholders::_1))
        .addRequirements(core::TaskRequirement_Connected::create({&d_targetJoints,&d_interpolatedJoints,&d_robot}))
        .addInputs(core::TaskInput_OnModification::create({&d_scheduler}))
        .addInputs(core::TaskInput_OnTaskValidation::create())
        ;

    }

    virtual void execute(core::TaskEvent * )
	{
		Joints & out = d_interpolatedJoints.beginEdit();

		Joints q   = d_robot.getValue().getJoints();
		Joints q_t = d_targetJoints.getValue();
		if(q_t.size()!=d_robot.getValue().size()) return;
		Joints dq  = q_t - q;  // initialization

		float minFact = 1.0;


		for (int i = 0; i < q.size(); i++) {
//			// Treshold angles between [0, M_PI[
//			q[i] = q[i] > 0 ? fmod(q[i], 2 * M_PI) : (-fmod(-q[i], 2 * M_PI) + 2 * M_PI);
//			q_t[i] = q_t[i] > 0 ? fmod(q_t[i], 2 * M_PI) : (-fmod(-q_t[i], 2 * M_PI) + 2 * M_PI);
//			dq[i] = q_t[i] - q[i];  // update dq
//			// unwrap angle displacement to never overpass half a turn
//			if (std::abs(dq[i]) > M_PI) {
//				dq[i] = dq[i] > 0 ? (dq[i] - 2 * M_PI) : (dq[i] + 2 * M_PI);
//			}

			// Treshold angles between [MIN, MAX[
			double min_2PI, max_2PI;
			std::tie(min_2PI,max_2PI) = d_robot.getValue().getJointLimit(i);

			q_t[i] = fmax(q_t[i],min_2PI);
			q_t[i] = fmin(q_t[i],max_2PI);
			dq[i] = q_t[i] - q[i];  // update dq

			// interpolate les erreurs angulaires
			if (std::abs(dq[i]) > std::numeric_limits<double>::epsilon()) {
				double fact = d_radPerTicks.getValue() / std::abs(dq[i]);
				if(d_impactAllJoints.getValue())
					minFact = fmin(minFact,std::min(1.0,fact));
				else
					dq[i] *= fact;
			}
		}
		out = q+dq*minFact;
		d_interpolatedJoints.endEdit();
	}

};

}
