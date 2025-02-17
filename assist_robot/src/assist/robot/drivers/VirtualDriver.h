#pragma once


#include <assist/core/model/Base.h>
#include <assist/core/model/nodes/TaskNode.h>
#include <assist/core/type/RigidTypes.h>
#include <assist/core/components/RTScheduler.h>
#include <assist/robot/ToolBox.h>
#include <assist/core/model/TaskPolicy.h>
#include <assist/robot/RobotModel.h>

namespace assist::robot::driver {

class VirtualDriver : public core::TaskNode {
public:

    core::DataLinkIn<RobotJoints> d_targetJoints;
	core::DataLinkIn<Rigid> d_targetPose;
    core::DataLinkIn<RobotModel> d_robot;

    core::DataOut<RobotJoints> d_currentJoints;
    core::DataOut<Rigid> d_currentPos;

	VirtualDriver()
    : d_targetJoints(initLink(&d_targetJoints, "targetJoints", "Target Joints"))
    , d_targetPose(initLink(&d_targetPose, "targetPose", "Target Joints"))
    , d_robot(initLink(&d_robot, "robot", "Robot on which the joint interpolation is made"))
    , d_currentJoints(initDataOut(&d_currentJoints, "currentJoints", "Target Joints"))
    , d_currentPos(initDataOut(&d_currentPos, "currentPos", "Target Joints"))
	{
        installTask("Joint update", std::bind(&VirtualDriver::jointUpdate,this,std::placeholders::_1))
        .addRequirements(core::TaskRequirement_Connected::create({&d_robot,&d_targetJoints}))
        .addInputs(core::TaskInput_OnModification::create({&d_targetJoints}))
        .addInputs(core::TaskInput_OnTaskValidation::create())
        ;

        installTask("Pose update",std::bind(&VirtualDriver::poseUpdate,this,std::placeholders::_1))
        .addRequirements(core::TaskRequirement_Connected::create({&d_robot,&d_targetPose}))
        .addInputs(core::TaskInput_OnModification::create({&d_targetPose}))
        .addInputs(core::TaskInput_OnTaskValidation::create())
        ;

//        installTask("Output update",std::bind(&VirtualDriver::outputUpdate,this,std::placeholders::_1))
//        .addRequirements(core::TaskRequirement_Connected::create({&d_robot}))
//        .addInputs(core::TaskInput_OnModification::create({&d_robot}))
//        .addInputs(core::TaskInput_OnTaskValidation::create())
//        ;


    }

    void jointUpdate(core::TaskEvent * ) {
        if (d_targetJoints.getValue().size() == d_robot.getValue().size()) {
            d_currentJoints.setValue(d_targetJoints.getValue());

            d_currentPos.setValue(d_robot.getValue().directModel(d_currentJoints.getValue()));
        }

	}

    virtual void poseUpdate(core::TaskEvent * /*ev*/) {
//        d_currentJoints.setValue(d_robot.getValue().directModel(d_currentJoints.getValue()));
//        d_currentPos.setValue(d_robot.getValue().directModel(d_currentJoints.getValue()));
//		d_robot.getValue().inverseModel(d_targetPose.getValue(), temp);
//        d_robot.beginEdit().setJoints(temp);
//        outputUpdate(ev);
	}


    void outputUpdate(core::TaskEvent *) {
//		if(!d_robot.isConnected())
//			return;
//		if(d_currentPose.isConnected())
//			d_currentPose.setValue(d_robot.getValue().getEEF());
//		if(d_currentJoints.isConnected())
//			d_currentJoints.setValue(d_robot.getValue().getJoints());

	}

};

}
