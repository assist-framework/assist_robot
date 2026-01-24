#pragma once

#include <assist/core/model/nodes/SimpleTaskNode.h>
#include <assist/robot/RobotModel.h>
#include <assist/core/model/tasks/TaskRequirements.h>

namespace assist::robot::transform {

class WorldToRobot : public core::SimpleTaskNode
                   , public core::TaskRequirement_Connected
                   , public core::TaskInput_OnModification
                   , public core::TaskInput_OnTaskValidation {
public:
    core::DataLinkIn<Rigid> d_pos_in_world;
    core::DataLinkIn<RobotTransform> d_transform;
    core::DataOut<Rigid> d_pos_in_robot;

    WorldToRobot()
        : d_pos_in_world(_init("pos_in_world", "Input pose in world frame"))
        , d_transform(_init("transform", "Robot transformation from world to robot frame"))
        , d_pos_in_robot(_init("pos_in_robot", "Output pose in robot frame"))
    {
        addRequirementsConnected({&d_pos_in_world, &d_transform});
    }

protected:
    void on_modification(core::TaskEvent_Modification *) override {
        computeTransform();
    }

    void on_validation(core::TaskEvent_TaskValidation *) override {
        computeTransform();
    }

private:
    void computeTransform() {
        d_pos_in_robot.setValue(d_transform.getValue().invmult(d_pos_in_world.getValue()));
    }
};

} // namespace assist::robot::transform
