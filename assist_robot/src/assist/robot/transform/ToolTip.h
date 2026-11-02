#pragma once

#include <assist/core/model/nodes/SimpleTaskNode.h>
#include <assist/core/model/tasks/TaskInputs.h>
#include <assist/core/type/RigidTypes.h>
#include <assist/core/type/Vec.h>

namespace assist::robot::transform {

/*!
* \class ToolTip
* \brief Pose of the tip of a tool from the pose of the tool and a fixed offset in the frame of the tool
*
* tip = pose * (offset, no rotation): the position of the tip is pose.center + pose.orientation * offset, its
* orientation is the one of the tool. The offset is in the units of the pose (cm in the world of Assist), for instance
* the tipOffset of a PivotCalibration.
*/
class ToolTip : public core::SimpleTaskNode
              , public core::TaskInput_OnModification
              , public core::TaskInput_OnTaskValidation {
public:
    core::DataLinkIn<Rigid> l_pose;
    core::Params<Vec3d> p_offset;
    core::DataOut<Rigid> d_tip;

    ToolTip()
    : l_pose(_init("pose", "Pose of the tool (for instance end_effector of a haptic device)"))
    , p_offset(_init(Vec3d(0, 0, 0), "offset", "Tip in the frame of the tool (units of the pose: cm in the world of Assist)"))
    , d_tip(_init("tip", "Pose of the tip of the tool"))
    {
        addInputModification({&l_pose, &p_offset});
    }

protected:
    // computed in the thread of the block that writes the pose (for instance the haptic thread)
    void on_modification(core::TaskEvent_Modification *) override { compute(); }
    void on_validation(core::TaskEvent_TaskValidation *) override { compute(); }

private:
    void compute() {
        if (!l_pose.isConnected()) return;
        const Rigid & pose = l_pose.getValue();
        d_tip.setValue(Rigid(pose.getCenter() + pose.getOrientation().rotate(p_offset.getValue()), pose.getOrientation()));
    }
};

} // namespace assist::robot::transform
