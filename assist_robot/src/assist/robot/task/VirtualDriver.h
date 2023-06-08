#pragma once


#include <assist/core/model/Base.h>
#include <assist/core/model/TaskNode.h>
#include <assist/core/type/RigidTypes.h>
#include <assist/core/components/RTScheduler.h>
#include <assist/robot/ToolBox.h>
#include <assist/robot/data/RobotInterface.h>
#include <assist/robot/data/RigidRobot.h>
#include <assist/core/model/TaskPolicy.h>



namespace assist::robot {

class VirtualDriver : public core::TaskNode {
public:

	core::DataLinkIn<Joints> d_targetJoints;
	core::DataLinkIn<Rigid> d_targetPose;
	core::DataLinkOut<Joints> d_currentJoints;
	core::DataLinkOut<Rigid> d_currentPose;
	core::DataLinkInOut<RobotInterface> d_robot;


	VirtualDriver()
    : d_targetJoints(initLink(&d_targetJoints, "targetJoints", "Target Joints"))
    , d_targetPose(initLink(&d_targetPose, "targetPose", "Target Joints"))
	, d_currentJoints(initLink(&d_currentJoints, "currentJoints", "Target Joints"))
    , d_currentPose(initLink(&d_currentPose, "currentPose", "Target Joints"))
    , d_robot(initLink(&d_robot, "robot", "Robot on which the joint interpolation is made"))
	{
        installTask({&d_targetJoints }, std::bind(&VirtualDriver::jointUpdate,this),"Joint update")
        .addPolicy<core::TaskPolicy_Required>(std::list<core::BaseLink*>{&d_robot,&d_targetJoints})
        .addPolicy<core::TaskPolicy_OnConnectionAndModification>();

        installTask({&d_targetPose }, std::bind(&VirtualDriver::poseUpdate,this),"Pose update")
        .addPolicy<core::TaskPolicy_Required>(std::list<core::BaseLink*>{&d_robot,&d_targetPose})
        .addPolicy<core::TaskPolicy_OnConnectionAndModification>();

        installTask({&d_robot }, std::bind(&VirtualDriver::outputUpdate,this),"Pose update")
        .addPolicy<core::TaskPolicy_OnConnectionAndModification>()
        .addPolicy<core::TaskPolicy_Required>(std::list<core::BaseLink*>{&d_robot});


    }

	virtual void jointUpdate()
	{
		d_robot.edit().setJoints(d_targetJoints.getValue());
		outputUpdate();
	}

	virtual void poseUpdate()
	{
		Joints temp;
		d_robot.getValue().inverseModel(d_targetPose.getValue(), temp);
        d_robot.edit().setJoints(temp);
		outputUpdate();
	}


	void outputUpdate()
	{
		if(!d_robot.isConnected())
			return;
		if(d_currentPose.isConnected())
			d_currentPose.setValue(d_robot.getValue().getEEF());
		if(d_currentJoints.isConnected())
			d_currentJoints.setValue(d_robot.getValue().getJoints());

	}
};

}
