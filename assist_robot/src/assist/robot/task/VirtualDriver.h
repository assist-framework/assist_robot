#pragma once


#include <assist/core/model/Base.h>
#include <assist/core/model/TaskNode.h>
#include <assist/core/components/RTScheduler.h>
#include <assist/robot/ToolBox.h>
#include <assist/robot/data/RobotInterface.h>
#include <assist/robot/data/RigidRobot.h>
#include <assist/core/model/TaskPolicy.h>



namespace assist::robot {

class VirtualDriver : public core::TaskNode {
public:

	core::DataLinkIn<Joints> d_targetJoints;
	core::DataLinkInOut<RobotInterface> d_robot;


	VirtualDriver()
    : d_targetJoints(initLink(&d_targetJoints, "targetJoints", "Target Joints"))
    , d_robot(initLink(&d_robot, "robot", "Robot on which the joint interpolation is made"))
	{
        installTask({&d_targetJoints }, std::bind(&VirtualDriver::execute,this))
                .setPolicy<core::TaskPolicy_Required>(std::list<core::BaseDataLink*>{&d_robot});
    }

	virtual void execute()
	{
		d_robot->beginEdit().setJoints(d_targetJoints->getValue());
	}

};

}
