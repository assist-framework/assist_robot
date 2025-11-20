#pragma once

#include <assist/core/model/Base.h>
#include <assist/core/model/nodes/SimpleTaskNode.h>
#include <assist/core/model/tasks/TaskRequirements.h>
#include <assist/core/type/RigidTypes.h>
#include <assist/core/components/RTScheduler.h>
#include <assist/robot/ToolBox.h>
#include <assist/robot/RobotModel.h>

namespace assist::robot::driver {

class VirtualDriver
    : public core::AssistNode
{
public:

    core::DataLinkIn<RobotJoints> d_targetJoints;
    core::DataLinkIn<Rigid> d_targetPose;
    core::DataLinkIn<RobotModel> d_robot;

    core::DataOut<RobotJoints> d_currentJoints;
    core::DataOut<Rigid> d_currentPos;

    #ifdef NOINPUT
    // =====================================================
    // Task: Joint update
    // =====================================================
    class Task_JointUpdate
        : public core::LocalTask<VirtualDriver>
        , public core::TaskRequirement<core::TaskRequirement_Connected>
        , public core::TaskInput<core::TaskInput_OnModification, core::TaskInput_OnTaskValidation>
    {
    public:
        Task_JointUpdate(const core::BaseInitTask & init) : core::LocalTask<VirtualDriver>(init) {}

        void on_modification(core::TaskEvent_Modification *) override {
            if (this->owner()->d_targetJoints.getValue().size() == this->owner()->d_robot.getValue().size()) {
                this->owner()->d_currentJoints.setValue(this->owner()->d_targetJoints.getValue());
                this->owner()->d_currentPos.setValue(this->owner()->d_robot.getValue().directModel(this->owner()->d_currentJoints.getValue()));
            }
        }

        void on_validation(core::TaskEvent_TaskValidation * ev) override {
            on_modification(nullptr);
        }
    };

    // =====================================================
    // Task: Pose update
    // =====================================================
    class Task_PoseUpdate
        : public core::LocalTask<VirtualDriver>
        , public core::TaskRequirement<core::TaskRequirement_Connected>
        , public core::TaskInput<core::TaskInput_OnModification, core::TaskInput_OnTaskValidation>
    {
    public:
        Task_PoseUpdate(const core::BaseInitTask & init) : core::LocalTask<VirtualDriver>(init) {}

        void on_modification(core::TaskEvent_Modification * /*ev*/) override {
            // Original code commented out:
            // d_currentJoints.setValue(d_robot.getValue().directModel(d_currentJoints.getValue()));
            // d_currentPos.setValue(d_robot.getValue().directModel(d_currentJoints.getValue()));
            // d_robot.getValue().inverseModel(d_targetPose.getValue(), temp);
            // d_robot.beginEdit().setJoints(temp);
            // outputUpdate(ev);
        }

        void on_validation(core::TaskEvent_TaskValidation * ev) override {
            on_modification(nullptr);
        }
    };

    // Tasks instances
    Task_JointUpdate m_task_jointUpdate;
    Task_PoseUpdate m_task_poseUpdate;

    VirtualDriver()
        : d_targetJoints(_init("targetJoints", "Target joint values for the virtual driver"))
        , d_targetPose(_init("targetPose", "Target end-effector pose for the virtual driver"))
        , d_robot(_init("robot", "Robot model used for kinematics"))
        , d_currentJoints(_init("currentJoints", "Current joint values of the virtual driver"))
        , d_currentPos(_init("currentPos", "Current end-effector pose of the virtual driver"))
        , m_task_jointUpdate(_init("joint_update", "Update joints from targetJoints"))
        , m_task_poseUpdate(_init("pose_update", "Update joints/pose from targetPose"))
    {
        m_task_jointUpdate.addRequirementsConnected({&d_robot, &d_targetJoints});
        m_task_jointUpdate.addInputModification({&d_targetJoints});

        m_task_poseUpdate.addRequirementsConnected({&d_robot, &d_targetPose});
        m_task_poseUpdate.addInputModification({&d_targetPose});
    }
    #else
    VirtualDriver()
        : d_targetJoints(_init("targetJoints", "Target joint values for the virtual driver"))
        , d_targetPose(_init("targetPose", "Target end-effector pose for the virtual driver"))
        , d_robot(_init("robot", "Robot model used for kinematics"))
        , d_currentJoints(_init("currentJoints", "Current joint values of the virtual driver"))
        , d_currentPos(_init("currentPos", "Current end-effector pose of the virtual driver"))
    {}
    #endif

    // keep original methods if externally referenced (no-op / preserved)
    void jointUpdate(core::TaskEvent *) {
        // kept for compatibility but not used by new task installation (local task used)
        if (d_targetJoints.getValue().size() == d_robot.getValue().size()) {
            d_currentJoints.setValue(d_targetJoints.getValue());
            d_currentPos.setValue(d_robot.getValue().directModel(d_currentJoints.getValue()));
        }
    }

    virtual void poseUpdate(core::TaskEvent * /*ev*/) {
        // preserved original commented logic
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
