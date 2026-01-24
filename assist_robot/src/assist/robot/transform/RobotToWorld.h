#pragma once

#include <assist/core/model/nodes/SimpleTaskNode.h>
#include <assist/robot/RobotModel.h>
#include <assist/core/type/Mat.h>
#include <assist/core/model/tasks/TaskRequirements.h>

namespace assist::robot::transform {

class RobotToWorld : public core::SimpleTaskNode
                   , public core::TaskRequirement_Connected
                   , public core::TaskInput_OnModification
                   , public core::TaskInput_OnTaskValidation {
public:
    core::DataLinkIn<Rigid> d_pos_in_robot;
    core::DataLinkIn<RobotTransform> d_transform;
    core::DataOut<Rigid> d_pos_in_world;

    RobotToWorld()
        : d_pos_in_robot(_init("pos_in_robot", "Position expressed in robot frame"))
        , d_transform(_init("transform", "Transform from robot to world frame"))
        , d_pos_in_world(_init("pos_in_world", "Position expressed in world frame"))
    {
        addRequirementsConnected({&d_pos_in_robot, &d_transform});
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
        d_pos_in_world.setValue(d_transform.getValue().mult(d_pos_in_robot.getValue()));
    }
};

} // namespace assist::robot::transform
