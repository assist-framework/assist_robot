#pragma once


#include <assist/core/model/Base.h>
#include <assist/core/model/TaskNode.h>
#include <assist/core/components/RTScheduler.h>
#include <assist/robot/ToolBox.h>
#include <assist/robot/RobotModel.h>
#include <assist/core/model/TaskPolicy.h>

namespace assist::robot::interpolation {

class JointInterpolation : public core::TaskNode {
public:
    core::Params<double> d_radPerTicks;
    core::Params<bool> d_impactAllJoints;

	core::DataLinkIn<core::DataRTScheduler> d_scheduler;
    core::DataLinkIn<RobotJoints> d_currJoints;
    core::DataLinkIn<RobotJoints> d_targetJoints;
    core::DataLinkIn<RobotModel> d_model;

    core::DataOut<RobotJoints> d_interpolatedJoints;



    JointInterpolation()
    : d_radPerTicks(initParams(&d_radPerTicks, 0.1, "radPerTicks", "Norm of the dq made for each tick"))
    , d_impactAllJoints(initParams(&d_impactAllJoints,true, "impactAllJoints", "Norm of the dq made for each tick"))
    , d_scheduler(initLink(&d_scheduler, "scheduler", "Scheduler"))
    , d_currJoints(initLink(&d_currJoints, "currJoints", "Target Joints"))
    , d_targetJoints(initLink(&d_targetJoints, "targetJoints", "Target Joints"))
    , d_model(initLink(&d_model, "model", "model of the robot"))
    , d_interpolatedJoints(initLink(&d_interpolatedJoints, "interpolatedJoints", "Curretn joint inputed in the robot"))
	{
        installTask("execute", std::bind(&JointInterpolation::execute,this,std::placeholders::_1))
        .addRequirements(core::TaskRequirement_Connected::create({&d_targetJoints,&d_interpolatedJoints,&d_currJoints,&d_model}))
        .addInputs(core::TaskInput_OnModification::create({&d_scheduler}))
        .addInputs(core::TaskInput_OnTaskValidation::create())
        ;

    }

    virtual void execute(core::TaskEvent * )
	{
        RobotJoints & out = d_interpolatedJoints.beginEdit();
        Eigen::VectorXd q;
        Eigen::VectorXd q_t;
        q.resize(d_model.getValue().size());
        q_t.resize(d_model.getValue().size());

        if (d_targetJoints.getValue().size() == d_model.getValue().size() && d_currJoints.getValue().size() == d_model.getValue().size()) {
            q   = d_currJoints.getValue();
            q_t = d_targetJoints.getValue();
        } else {
            //recopy target on interpolated, allows at least to have the correct joints size to start the graph
            out = RobotJoints(q_t);
            d_interpolatedJoints.endEdit();
            return; //error, different joints size;
        }

        if(q_t.size()!=d_currJoints.getValue().size()) return;

        Eigen::VectorXd dq  = q_t - q;  // initialization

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
            std::tie(min_2PI,max_2PI) = d_model.getValue().getJointLimit(i);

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
        out = RobotJoints(q+dq*minFact);
		d_interpolatedJoints.endEdit();
	}

};

}
