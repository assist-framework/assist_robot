#pragma once

#include <assist/core/model/Base.h>
#include <assist/core/model/TaskNode.h>
#include <assist/robot/ToolBox.h>
#include <assist/robot/data/RobotInterface.h>
#include <assist/robot/data/RigidRobot.h>
#include <assist/core/model/TaskPolicy.h>


namespace assist::robot {

class DirectModel : public core::TaskNode
{
public:
    core::DataLinkOut<Rigid> d_eefPose;
	core::DataLinkIn<Joints> d_joints;
	core::DataLinkInOut<RobotInterface> d_robot;

	DirectModel()
	: d_eefPose (initLink(&d_eefPose,"eefPose", "Volumic image input"))
	, d_joints(initLink(&d_eefPose,"joints", "2D image output"))
	, d_robot(initLink(&d_robot,"robot", "2D image output"))
	{
        installTask("execute", std::bind(&DirectModel::execute,this,std::placeholders::_1))
        .addRequirements(core::TaskRequirement_Connected::create({&d_eefPose,&d_robot,&d_joints}))
        .addInputs(core::TaskInput_OnModification::create({&d_joints,&d_robot}))
        .addInputs(core::TaskInput_OnTaskValidation::create())
        ;
	}

    virtual void execute(core::TaskEvent *)
	{
		Joints inputJoints = d_joints.getValue();
		const RobotInterface& robot = d_robot.getValue();
		Rigid EEF = robot.directModel(inputJoints);
		EEF.getOrientation().normalize();
		d_eefPose.setValue(EEF);

	}
};
}
