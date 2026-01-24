#pragma once

#include <assist/core/model/nodes/SimpleTaskNode.h>
#include <assist/robot/ToolBox.h>
#include <assist/robot/RobotModel.h>
#include <assist/core/model/tasks/TaskRequirements.h>

namespace assist::robot::kinematics {

class DirectModel : public core::SimpleTaskNode
                  , public core::TaskRequirement_Connected
                  , public core::TaskInput_OnModification
                  , public core::TaskInput_OnTaskValidation {
public:
    core::DataLinkOut<Rigid> d_eefPose;
    core::DataLinkIn<RobotJoints> d_joints;
    core::DataLinkIn<RobotModel> d_robot;

    DirectModel()
        : d_eefPose(_init("eefPose", "Output end-effector pose"))
        , d_joints(_init("joints", "Input joint positions"))
        , d_robot(_init("robot", "Reference robot model"))
    {
        addRequirementsConnected({&d_eefPose, &d_joints, &d_robot});
        addInputModification({&d_joints, &d_robot});
    }

protected:

    void on_modification(core::TaskEvent_Modification *) override {
        executeTask();
    }

    void on_validation(core::TaskEvent_TaskValidation *) override {
        executeTask();
    }

private:
    void executeTask() {
        const RobotJoints & inputJoints = d_joints.getValue();
        const RobotModel & robot = d_robot.getValue();
        Rigid EEF = robot.directModel(inputJoints);
        EEF.getOrientation().normalize();
        d_eefPose.setValue(EEF);
    }
};

} // namespace assist::robot::kinematics
