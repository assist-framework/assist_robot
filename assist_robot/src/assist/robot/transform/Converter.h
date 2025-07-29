#pragma once

#include <assist/core/model/nodes/TaskNode.h>
#include <assist/robot/RobotModel.h>
#include <assist/core/model/TaskPolicy.h>

namespace assist::robot::transform {

class Converter : public core::TaskNode {
public:

    core::DataLinkIn<Rigid> d_pos_to_convert;
    core::DataLinkOut<Rigid> d_pos_converted;
    core::Params<bool> d_convertMilimeterToMeter;

    Converter()
    : d_pos_to_convert(initLink(&d_pos_to_convert,"pos_to_convert", "Pose to be converted"))
    , d_pos_converted(initLink(&d_pos_converted,"pos_converted", "Converted pose"))
    , d_convertMilimeterToMeter(initParams(&d_convertMilimeterToMeter,"convert_mm_to_m", "Convert from mm to m?"))
    {
        installTask("convert", std::bind(&Converter::convert,this,std::placeholders::_1))
        .addRequirements(core::TaskRequirement_Connected::create({&d_pos_to_convert,&d_pos_converted}))
        .addInputs(core::TaskInput_OnModification::create({&d_pos_to_convert}))
        .addInputs(core::TaskInput_OnTaskValidation::create())
        ;
    }
    void convert(core::TaskEvent *) {
        Rigid pos = d_pos_to_convert.getValue();
        Rigid posConverted;
        if (d_convertMilimeterToMeter.getValue())
            d_pos_converted.setValue(Rigid(pos.getCenter() / 1000, pos.getOrientation()));
        else
            d_pos_converted.setValue(Rigid(pos.getCenter() * 1000, pos.getOrientation()));
    }


};

}

