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
	core::DataLinkIn<Joints> d_joints;
	core::DataLinkOut<Rigid> d_eefPose;
	core::DataLinkInOut<RobotInterface> d_robot;

	DirectModel()
	: d_eefPose (initLink(&d_eefPose,"eefPose", "Volumic image input"))
	, d_joints(initLink(&d_eefPose,"joints", "2D image output"))
	, d_robot(initLink(&d_robot,"robot", "2D image output"))
	{
		installTask(std::bind(&DirectModel::execute,this))
				.addRequirements<core::TaskRequirement_Connected>({&d_eefPose,&d_robot,&d_joints})
				.addInputs<core::TaskInput_OnEvent<core::TaskEvent_Modification> >({&d_joints,&d_robot})
				.addInputs<core::TaskInput_OnTaskValidation >();

	}

	virtual void execute()
	{
		Joints inputJoints = d_joints.getValue();
		const RobotInterface& robot = d_robot.getValue();
		Rigid EEF = robot.directModel(inputJoints);
		EEF.getOrientation().normalize();
		d_eefPose.setValue(EEF);

	}
};
}
