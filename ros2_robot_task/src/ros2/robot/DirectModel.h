#pragma once

#include <ros2/flow/model/Base.h>
#include <ros2/flow/model/TaskNode.h>
#include <ros2/robot/ToolBox.h>
#include <ros2/robot/RobotInterface.h>
#include <ros2/robot/RigidRobot.h>


namespace ros2::robot {

class DirectModel : public flow::TaskNode
{
public:
	flow::DataLinkIn<Joints> d_joints;
	flow::DataLinkOut<Rigid> d_eefPose;
	flow::DataLinkInOut<RobotInterface> d_robot;

	DirectModel()
	: d_eefPose (initLink(&d_eefPose,"eefPose", "Volumic image input"))
	, d_joints(initLink(&d_eefPose,"joints", "2D image output"))
	, d_robot(initLink(&d_robot,"robot", "2D image output"))
	{
		d_joints.addOption(flow::LinkOption::REQUIRED);
		d_eefPose.addOption(flow::LinkOption::REQUIRED);
	}

	virtual void execute() override
	{
		Joints inputJoints = d_joints->getValue();
		const RobotInterface& robot = d_robot->getValue();
		Rigid EEF = robot.directModel(inputJoints);
		EEF.getOrientation().normalize();
		d_eefPose->setValue(EEF);

	}
};
}
