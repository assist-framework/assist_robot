#pragma once

#include <assist/core/model/nodes/SimpleTaskNode.h>
#include <assist/robot/RobotModel.h>
#include <assist/core/model/tasks/TaskRequirements.h>

namespace assist::robot::transform {

class Converter : public core::SimpleTaskNode
                , public core::TaskRequirement_Connected
                , public core::TaskInput_OnModification
                , public core::TaskInput_OnTaskValidation {
public:
    core::DataLinkIn<Rigid> d_pos_to_convert;
    core::DataLinkOut<Rigid> d_pos_converted;
    core::Params<bool> d_convertMilimeterToMeter;

    Converter()
        : d_pos_to_convert(_init("pos_to_convert", "Pose to be converted"))
        , d_pos_converted(_init("pos_converted", "Converted pose"))
        , d_convertMilimeterToMeter(_init("convert_mm_to_m", "Convert from millimeters to meters if true"))
    {
        addRequirementsConnected({&d_pos_to_convert, &d_pos_converted});
        addInputModification({&d_pos_to_convert, &d_convertMilimeterToMeter});
    }

protected:
    void on_modification(core::TaskEvent_Modification *) override {
        convert();
    }

    void on_validation(core::TaskEvent_TaskValidation *) override {
        convert();
    }

private:
    void convert() {
        Rigid pos = d_pos_to_convert.getValue();
        if (d_convertMilimeterToMeter.getValue())
            d_pos_converted.setValue(Rigid(pos.getCenter() / 1000.0, pos.getOrientation()));
        else
            d_pos_converted.setValue(Rigid(pos.getCenter() * 1000.0, pos.getOrientation()));
    }
};

} // namespace assist::robot::transform
