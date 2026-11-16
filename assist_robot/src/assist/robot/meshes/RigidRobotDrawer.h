#pragma once

#include <assist/core/model/nodes/SimpleTaskNode.h>
#include <assist/core/model/tasks/TaskRequirements.h>
#include <assist/robot/RobotModel.h>

namespace assist::robot::meshes {

/**
 * Compatibility replacement for the historical RigidRobot RobotDrawer.
 *
 * That drawer exposed the robot as a graph component but its visual model had
 * no meshes and its axis rendering code was disabled. Keeping this explicit
 * input-only task preserves that graph contract without fabricating geometry.
 */
class RigidRobotDrawer : public core::SimpleTaskNode,
                         public core::TaskRequirement_Connected,
                         public core::TaskInput_OnTaskValidation {
public:
    core::DataLinkIn<RobotModel> d_input;

    RigidRobotDrawer()
        : d_input(_init("input", "Rigid robot model exposed to the visual graph"))
    {
        addRequirementsConnected({&d_input});
    }

protected:
    void on_validation(core::TaskEvent_TaskValidation*) override {}
};

} // namespace assist::robot::meshes
