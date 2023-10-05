#pragma once

#include <assist/core/model/Base.h>
#include <assist/core/model/TaskNode.h>
#include <assist/robot/ToolBox.h>
#include <assist/robot/data/RobotInterface.h>
#include <assist/robot/data/RigidRobot.h>
#include <assist/core/model/TaskPolicy.h>

#include <assist/core/components/RTScheduler.h>


namespace assist::robot {

class RobotInsight : public core::TaskNode
{
public:
    core::DataLinkIn<assist::core::DataRTScheduler> d_scheduler;
    core::DataLinkOut<robot::Joints> d_joints;
    core::DataLinkOut<Rigid3d> d_eefPose;
    core::DataLinkIn<RobotInterface> d_robot;
	core::DataLinkOut<unsigned> d_size;

	RobotInsight()
    : d_scheduler(initLink(&d_scheduler,"scheduler", "Scheduler"))
    , d_joints(initLink(&d_joints,"joints", "Joints"))
    , d_eefPose (initLink(&d_eefPose,"eefPose", "End Effector Pose"))
    , d_robot(initLink(&d_robot,"robot", "Robot"))
    , d_size(initLink(&d_size,"size", "Size"))
	{
        installTask("execute", std::bind(&RobotInsight::execute,this,std::placeholders::_1))
        .addRequirements(core::TaskRequirement_Connected::create({&d_scheduler, &d_robot, &d_eefPose}))
        .addInputs(core::TaskInput_OnModification::create({&d_scheduler}))
//                .addInputs(core::TaskInput_OnModification::create({&d_robot}))
        .addInputs(core::TaskInput_OnTaskValidation::create());


	}

    virtual void execute(core::TaskEvent *)
	{
        std::cout << "Executing ROBOT INSIGHT" << std::endl;
        std::cout << "d_eefPose.isConnected:" << d_eefPose.isConnected() <<std::endl;
        std::cout << "d_robot.isConnected:" << d_robot.isConnected() <<std::endl;

//        if(d_eefPose.isConnected())
//        {
            std::cout << "Setting EEF" << d_robot.getValue().getEEF() << std::endl;
            d_eefPose.setValue(d_robot.getValue().getEEF());

//        }
//        if(d_joints.isConnected())
//            d_joints.setValue(d_robot.getValue().getJoints());

        if(d_size.isConnected())
            d_size.setValue(d_robot.getValue().size());
	}
};
}
