#pragma once


#include <ros2/flow/model/Base.h>
#include <ros2/flow/model/TaskNode.h>
#include <ros2/flow/components/RTScheduler.h>
#include <ros2/robot/ToolBox.h>
#include <ros2/robot/RobotInterface.h>
#include <ros2/robot/RigidRobot.h>



namespace ros2::robot {

class VirtualDriver : public flow::TaskNode {
public:

	flow::DataLinkIn<Joints> d_targetJoints;
	flow::DataLinkInOut<RobotInterface> d_robot;


	VirtualDriver()
    : d_targetJoints(initLink(&d_targetJoints, "targetJoints", "Target Joints"))
    , d_robot(initLink(&d_robot, "robot", "Robot on which the joint interpolation is made"))
	{
		d_targetJoints.addOption(flow::LinkOption::REQUIRED);
		d_robot.addOption(flow::LinkOption::REQUIRED | flow::LinkOption::NO_CALLBACK);
    }

	virtual void execute() override
	{
		d_robot->beginEdit().setJoints(d_targetJoints->getValue());
	}

};

}
