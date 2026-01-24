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


    class JointUpdateTask : public core::LocalTask
                          , public core::TaskRequirement_Connected
                          , public core::TaskInput_OnModification
                          , public core::TaskInput_OnTaskValidation {
    public:

        core::DataLinkIn<RobotModel> & d_robot;
        core::DataLinkIn<RobotJoints> & d_targetJoints;
        core::DataOut<RobotJoints> & d_currentJoints;
        core::DataOut<Rigid> & d_currentPos;

        JointUpdateTask(VirtualDriver * driver)
        : core::TaskRequirement_Connected(&driver->d_robot, &driver->d_targetJoints)
        , core::TaskInput_OnModification(&driver->d_robot, &driver->d_targetJoints)
        , d_robot(driver->d_robot)
        , d_targetJoints(driver->d_targetJoints)
        , d_currentJoints(driver->d_currentJoints)
        , d_currentPos(driver->d_currentPos)
        {}

        // keep original methods if externally referenced (no-op / preserved)
        void on_modification(core::TaskEvent_Modification *) override {
            // kept for compatibility but not used by new task installation (local task used)
            if (d_targetJoints.getValue().size() == d_robot.getValue().size()) {
                d_currentJoints.setValue(d_targetJoints.getValue());
                d_currentPos.setValue(d_robot.getValue().directModel(d_currentJoints.getValue()));
            }
        }

        void on_validation(core::TaskEvent_TaskValidation *) override {
            on_modification(NULL);
        }
    };


    class PoseUpdateTask : public core::LocalTask
                         , public core::TaskRequirement_Connected
                         , public core::TaskInput_OnModification
                         , public core::TaskInput_OnTaskValidation {
    public:

        core::DataLinkIn<RobotModel> & d_robot;
        core::DataLinkIn<Rigid> & d_targetPose;
        core::DataOut<RobotJoints> & d_currentJoints;
        core::DataOut<Rigid> & d_currentPos;

        PoseUpdateTask(VirtualDriver * driver)
        : core::TaskRequirement_Connected(&driver->d_robot, &driver->d_targetPose)
        , core::TaskInput_OnModification(&driver->d_robot, &driver->d_targetPose)
        , d_robot(driver->d_robot)
        , d_targetPose(driver->d_targetPose)
        , d_currentJoints(driver->d_currentJoints)
        , d_currentPos(driver->d_currentPos)
        {}

        // keep original methods if externally referenced (no-op / preserved)
        void on_modification(core::TaskEvent_Modification *) override {
            // d_currentJoints.setValue(d_robot.getValue().directModel(d_currentJoints.getValue()));
            // d_currentPos.setValue(d_robot.getValue().directModel(d_currentJoints.getValue()));
            // d_robot.getValue().inverseModel(d_targetPose.getValue(), temp);
            // d_robot.beginEdit().setJoints(temp);
            // outputUpdate(ev);
        }

        void on_validation(core::TaskEvent_TaskValidation *) override {
            on_modification(NULL);
        }

        void outputUpdate() {
            // if(!d_robot.isConnected())
            //     return;
            // if(d_currentPose.isConnected())
            //     d_currentPose.setValue(d_robot.getValue().getEEF());
            // if(d_currentJoints.isConnected())
            //     d_currentJoints.setValue(d_robot.getValue().getJoints());
        }
    };

    VirtualDriver()
        : d_targetJoints(_init("targetJoints", "Target joint values for the virtual driver"))
        , d_targetPose(_init("targetPose", "Target end-effector pose for the virtual driver"))
        , d_robot(_init("robot", "Robot model used for kinematics"))
        , d_currentJoints(_init("currentJoints", "Current joint values of the virtual driver"))
        , d_currentPos(_init("currentPos", "Current end-effector pose of the virtual driver"))
    {
        installTask<JointUpdateTask>("joint_update", "Update joints from targetJoints",this);
        installTask<PoseUpdateTask>("pose_update", "Update joints from targetJoints",this);
    }



};
} // namespace assist::robot::driver
