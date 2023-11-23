#pragma once

#include <assist/core/model/TaskNode.h>
#include <assist/robot/RobotModel.h>
#include <assist/core/model/TaskPolicy.h>

namespace assist::robot {

class WorldToRobot : public core::TaskNode {
public:

    core::DataLinkIn<Rigid> d_pos_in_world;
    core::DataLinkIn<Mat4x4d> d_transform;
    core::DataOut<Rigid> d_pos_in_robot;

    WorldToRobot()
    : d_pos_in_world (initLink(&d_pos_in_world,"pos_in_world", "Volumic image input"))
    , d_transform(initLink(&d_transform,"transform", "2D image output"))
    , d_pos_in_robot(initLink(&d_pos_in_robot,"pos_in_robot", "2D image output"))
    {
        installTask("computeTransform", std::bind(&WorldToRobot::computeTransform,this,std::placeholders::_1))
        .addRequirements(core::TaskRequirement_Connected::create({&d_pos_in_robot,&d_transform,&d_pos_in_world}))
        .addInputs(core::TaskInput_OnModification::create({&d_pos_in_robot,&d_transform}))
        .addInputs(core::TaskInput_OnTaskValidation::create())
        ;

    }

    void computeTransform(core::TaskEvent *) {
        std::cerr << "Compute transform not implemented !!!" << std::endl;
        d_pos_in_robot.setValue(d_pos_in_world.getValue());
    }

};

}

