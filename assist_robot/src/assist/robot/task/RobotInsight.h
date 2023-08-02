#pragma once

#include <assist/core/model/Base.h>
#include <assist/core/model/TaskNode.h>
#include <assist/robot/ToolBox.h>
#include <assist/robot/data/RobotInterface.h>
#include <assist/robot/data/RigidRobot.h>
#include <assist/core/model/TaskPolicy.h>


namespace assist::robot {

class RobotInsight : public core::TaskNode
{
public:
	core::DataLinkOut<robot::Joints> d_joints;
	core::DataLinkOut<Rigid> d_eefPose;
    core::DataLinkIn<RobotInterface> d_robot;
	core::DataLinkOut<unsigned> d_size;

	RobotInsight()
	: d_joints(initLink(&d_eefPose,"joints", "2D image output"))
    , d_eefPose (initLink(&d_eefPose,"eefPose", "Volumic image input"))
	, d_robot(initLink(&d_robot,"robot", "2D image output"))
	, d_size(initLink(&d_size,"size", "2D image output"))
	{
        m_localTask = installTask("execute", std::bind(&RobotInsight::execute,this,std::placeholders::_1))
        .addInputs<core::TaskInput_OnEvent<core::TaskEvent_Modification> >({&d_robot});
	}

    virtual void init() override
    {
        m_localTask->execute(core::TaskEvent::create<core::TaskEvent>());
    }

    virtual void execute(core::TaskEvent * )
	{
        if(d_eefPose.isConnected())
            d_eefPose.setValue(d_robot.getValue().getEEF());
        if(d_joints.isConnected())
            d_joints.setValue(d_robot.getValue().getJoints());
        if(d_size.isConnected())
            d_size.setValue(d_robot.getValue().size());
	}

    core::LocalTask::SPtr m_localTask;
};
}
