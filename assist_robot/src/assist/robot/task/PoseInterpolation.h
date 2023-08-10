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
	core::Params<double> d_distancePerSec;
	core::Params<double> d_radPerSec;


    PoseInterpolation()
    : d_scheduler(initLink(&d_scheduler, "scheduler", "Scheduler"))
    , d_targetPose(initLink(&d_targetPose, "targetPose", "Target Joints"))
    , d_interpolatedPose(initLink(&d_interpolatedPose, "interpolatedPose", "Curretn joint inputed in the robot"))
    , d_robot(initLink(&d_robot, "robot", "Robot on which the joint interpolation is made"))
    , d_distancePerSec(initParams(&d_distancePerSec, 0.1, "mPerS", "Norm of the dq made for each tick"))
    , d_radPerSec(initParams(&d_radPerSec, 0.1, "radPerS", "Norm of the dq made for each tick"))
	{
        installTask("execute", std::bind(&PoseInterpolation::execute,this,std::placeholders::_1))
        .addRequirements(core::TaskRequirement_Connected::create({&d_targetPose,&d_interpolatedPose,&d_robot}))
        .addInputs(core::TaskInput_OnModification::create({&d_scheduler}))
        .addInputs(core::TaskInput_OnTaskValidation::create())
        ;

		m_init = false;
    }

    virtual void execute(core::TaskEvent *)
	{
		if(!m_init)
		{
			m_lastTime = std::chrono::high_resolution_clock::now();
			m_init = true;
		}

		std::chrono::high_resolution_clock::time_point now = std::chrono::high_resolution_clock::now();

		double distancePerTicks = d_distancePerSec.getValue() * std::chrono::duration_cast<std::chrono::microseconds>(now - m_lastTime).count()/1000000.0;
		double radPerTicks      = d_radPerSec.getValue()      * std::chrono::duration_cast<std::chrono::microseconds>(now - m_lastTime).count()/1000000.0;

		m_lastTime = now;

		Rigid3d q   = d_robot.getValue().getEEF();
		Rigid3d q_t = d_targetPose.getValue();

		Vec3d dp = q_t.getCenter() - q.getCenter();
		Quat dq = q.getOrientation().inverse()*q_t.getOrientation();




		double factThe  = 1;
		double factPose = 1;

		if (distancePerTicks == 0.0) {
			dp = Vec3d(0, 0, 0);
		} else if (dp.norm() > std::numeric_limits<double>::epsilon()) {
			factPose = distancePerTicks / dp.norm();
			factPose = (factPose > 1) ? 1 : factPose;
		}


		double d_the;
		Vec3d temp;
		dq.quatToAxis(temp, d_the);

		if (radPerTicks == 0.0) {
			d_the = 0;
		} else if (d_the > std::numeric_limits<double>::epsilon()) {
			factThe = radPerTicks / d_the;
			factThe = (factThe > 1) ? 1 : factThe;
		}

		double fact = fmin(factPose, factThe);
		dp         = dp * fact;
		d_the       = d_the * fact;
		dq.axisToQuat(temp, d_the);
		d_interpolatedPose.setValue(Rigid(q.getCenter() + dp, q.getOrientation() * dq));

	}

	bool m_init;
	std::chrono::high_resolution_clock::time_point m_lastTime;

};

}
