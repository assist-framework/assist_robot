#pragma once

#include <assist/core/model/Base.h>
#include <assist/core/model/nodes/SimpleTaskNode.h>
#include <assist/core/model/tasks/TaskRequirements.h>
#include <assist/core/type/RigidTypes.h>
#include <assist/core/components/RTScheduler.h>
#include <assist/robot/ToolBox.h>
#include <assist/robot/RobotModel.h>

namespace assist::robot::driver {

class VirtualDriver : public core::TaskNode
{
public:

    core::DataLinkIn<RobotJoints> d_targetJoints;
    core::DataLinkIn<Rigid> d_targetPose;
    core::DataLinkIn<RobotModel> d_robot;

    core::DataOut<RobotJoints> d_currentJoints;
    core::DataOut<Rigid> d_currentPos;

    VirtualDriver()
        : d_targetJoints(_init("targetJoints", "Target joint values for the virtual driver"))
        , d_targetPose(_init("targetPose", "Target end-effector pose for the virtual driver"))
        , d_robot(_init("robot", "Robot model used for kinematics"))
        , d_currentJoints(_init("currentJoints", "Current joint values of the virtual driver"))
        , d_currentPos(_init("currentPos", "Current end-effector pose of the virtual driver"))
    {

        installTask("joint_update", "Update joints from targetJoints")
        .addRequirement<core::TaskRequirement_Connected>(&d_robot, &d_targetJoints)
        .addInput<core::TaskInput_OnModification>(core::make_trampoline<&VirtualDriver::joint_update>(),this,&d_robot, &d_targetJoints)
        .addInput<core::TaskInput_OnTaskValidation>(core::make_trampoline<&VirtualDriver::joint_validation>(),this);

        installTask("pose_update", "Update joints from targetJoints")
        .addRequirement<core::TaskRequirement_Connected>(&d_robot, &d_targetJoints)
        .addInput<core::TaskInput_OnModification>(core::make_trampoline<&VirtualDriver::pose_update>(),this,&d_targetPose)
        .addInput<core::TaskInput_OnTaskValidation>(core::make_trampoline<&VirtualDriver::pose_validation>(),this);
    }

    void joint_validation(core::TaskEvent_TaskValidation *) {
        joint_update(NULL);
    }

    // keep original methods if externally referenced (no-op / preserved)
    void joint_update(core::TaskEvent_Modification *) {
        // kept for compatibility but not used by new task installation (local task used)
        if (d_targetJoints.getValue().size() == d_robot.getValue().size()) {
            d_currentJoints.setValue(d_targetJoints.getValue());
            d_currentPos.setValue(d_robot.getValue().directModel(d_currentJoints.getValue()));
        }
    }

    void pose_validation(core::TaskEvent_TaskValidation * /*ev*/) {
        pose_update(NULL);
    }

    void pose_update(core::TaskEvent_Modification * /*ev*/) {
        // d_currentJoints.setValue(d_robot.getValue().directModel(d_currentJoints.getValue()));
        // d_currentPos.setValue(d_robot.getValue().directModel(d_currentJoints.getValue()));
        // d_robot.getValue().inverseModel(d_targetPose.getValue(), temp);
        // d_robot.beginEdit().setJoints(temp);
        // outputUpdate(ev);
    }

    void outputUpdate(core::TaskEvent *) {
        // preserved original commented logic
        // if(!d_robot.isConnected())
        //     return;
        // if(d_currentPose.isConnected())
        //     d_currentPose.setValue(d_robot.getValue().getEEF());
        // if(d_currentJoints.isConnected())
        //     d_currentJoints.setValue(d_robot.getValue().getJoints());
    }

};
} // namespace assist::robot::driver
