#pragma once

#include <assist/core/model/Base.h>
#include <assist/core/model/nodes/TaskNode.h>
#include <assist/robot/ToolBox.h>
#include <assist/robot/RobotModel.h>
#include <assist/core/model/TaskPolicy.h>

namespace assist::robot::kinematics {

class DirectModel : public core::TaskNode {
public:
    core::DataLinkOut<Rigid> d_eefPose;
    core::DataLinkIn<RobotJoints> d_joints;
    core::DataLinkIn<RobotModel> d_robot;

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

    virtual void execute(core::TaskEvent *) {
        const RobotJoints & inputJoints = d_joints.getValue();
        const RobotModel& robot = d_robot.getValue();
		Rigid EEF = robot.directModel(inputJoints);
		EEF.getOrientation().normalize();
		d_eefPose.setValue(EEF);

	}
};
}
