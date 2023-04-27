#pragma once


#include <assist/core/model/Base.h>
#include <assist/core/model/TaskNode.h>
#include <assist/core/components/RTScheduler.h>
#include <assist/robot/ToolBox.h>
#include <assist/robot/data/RobotInterface.h>
#include <assist/robot/data/RigidRobot.h>
#include <assist/core/model/TaskPolicy.h>
#include <assist/core/type/RigidTypes.h>



namespace assist::robot {

class PoseInterpolation : public core::TaskNode {
public:

	core::DataLinkIn<core::DataRTScheduler> d_scheduler;
	core::DataLinkIn<Rigid3d> d_targetPose;
	core::DataLinkOut<Rigid3d> d_interpolatedPose;
	core::DataLinkInOut<RobotInterface> d_robot;
	core::Params<double> d_radPerTicks;
	core::Params<double> d_distancePerTicks;


    PoseInterpolation()
    : d_scheduler(initLink(&d_scheduler, "scheduler", "Scheduler"))
    , d_targetPose(initLink(&d_targetPose, "targetPose", "Target Joints"))
    , d_interpolatedPose(initLink(&d_interpolatedPose, "interpolatedPose", "Curretn joint inputed in the robot"))
    , d_robot(initLink(&d_robot, "robot", "Robot on which the joint interpolation is made"))
    , d_distancePerTicks(initParams(&d_distancePerTicks, 0.1, "distancePerTicks", "Norm of the dq made for each tick"))
    , d_radPerTicks(initParams(&d_radPerTicks, 0.1, "radPerTicks", "Norm of the dq made for each tick"))
	{
        installTask({&d_scheduler }, std::bind(&PoseInterpolation::execute,this))
                .addPolicy<core::TaskPolicy_Required>(std::list<core::BaseLink*>{&d_targetPose,&d_interpolatedPose,&d_robot});

    }

	virtual void execute()
	{
		Rigid3d & out = d_interpolatedPose->beginEdit();

		Rigid3d q   = d_robot->getValue().getEEF();
		Rigid3d q_t = d_targetPose->getValue();

		Vec3d dp = q_t.getCenter() - q.getCenter();
		Quat dq = q.getOrientation().inverse()*q_t.getOrientation();


		double factThe  = 1;
		double factPose = 1;

		if (d_distancePerTicks.getValue() == 0.0) {
			dp = Vec3d(0, 0, 0);
		} else if (dp.norm() > std::numeric_limits<double>::epsilon()) {
			factPose = d_distancePerTicks.getValue() / dp.norm();
			factPose = factPose > 1 ? 1 : factPose;
		}


		double d_the;
		Vec3d temp;
		dq.quatToAxis(temp, d_the);

		if (d_radPerTicks.getValue() == 0.0) {
			d_the = 0;
		} else if (d_the > std::numeric_limits<double>::epsilon()) {
			factThe = d_radPerTicks.getValue() / d_the;
			factThe = factThe > 1 ? 1 : factThe;
		}

		double fact = fmin(factPose, factThe);
		dp         = dp * fact;
		d_the       = d_the * fact;
		dq.axisToQuat(temp, d_the);
		d_interpolatedPose->setValue(Rigid(q.getCenter() + dp, q.getOrientation() * dq));
//
//		Joints dq  = q_t - q;  // initialization
//
//		for (int i = 0; i < q.size(); i++) {
//
//			double min_2PI, max_2PI;
//			std::tie(min_2PI,max_2PI) = d_robot.getValue().getJointLimit(i);
//
//			q_t[i] = fmax(q_t[i],min_2PI);
//			q_t[i] = fmin(q_t[i],max_2PI);
//			dq[i] = q_t[i] - q[i];  // update dq
//
//			// interpolate les erreurs angulaires
//			if (std::abs(dq[i]) > std::numeric_limits<double>::epsilon()) {
//				double fact = d_radPerTicks.getValue() / std::abs(dq[i]);
//				fact        = std::min(1.0,fact);
//				dq[i] *= fact;
//			}
//		}
//		out = q+dq;
//		d_interpolatedJoints->endEdit();
	}

};

}
