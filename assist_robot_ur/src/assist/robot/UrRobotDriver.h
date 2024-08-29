#pragma once
#include <assist/core/model/Base.h>
#include <assist/core/helper/Scheduler.h>
#include <chrono>

#include <assist/core/components/RTScheduler.h>
#include <assist/core/model/DataNode.h>
#include <assist/core/model/TaskNode.h>
#include <assist/core/model/TaskPolicy.h>

#include <assist/core/components/RTScheduler.h>

#include <assist/robot/ToolBox.h>
#include "ur_robot_driver/hardware_interface.hpp"
#include "ur_client_library/ur/ur_driver.h"

namespace assist::robot::ur {

class UrRobotDriver : public core::TaskNode {
public:

    DataLinkIn<RobotJoints> d_targetJoints;
    DataLinkIn<Rigid> d_targetPose;

    DataOut<RobotJoints> d_currentJoints;
    DataOut<Rigid> d_currentPos;

    Params<std::string> d_ur_type;
    Params<std::string> d_robot_ip;
    Params<std::string> d_controller;

/*!
* \fn OpenCVScheduler()
* \brief Scheduler constructor
*/
    UrRobotDriver()
    : d_targetJoints(initLink(&d_targetJoints, "targetJoints", "Target Joints for the Robot"))
    , d_targetPose(initLink(&d_targetPose, "targetPose", "Target Pos for EEF"))
    , d_currentJoints(initData(&d_currentJoints, "currentJoints", "current Joints of the Robot"))
    , d_currentPos(initData(&d_currentPos, "currentPos", "current Pos of EEF"))
    , d_ur_type(initParams(&d_ur_type, (std::string)"ur3e" , "ur_type", "Robot type"))
    , d_robot_ip(initParams(&d_robot_ip, (std::string)"172.17.0.2", "robot_ip", "robot ip"))
    , d_controller(initParams(&d_controller, (std::string)"forward_position_controller", "controller", "controller used"))
    {
        installTask("ExecuteDriver", std::bind(&UrRobotDriver::execute,this,std::placeholders::_1))
        .addRequirements(core::TaskRequirement_Connected::create({&d_targetJoints}))
        .addInputs(core::TaskInput_OnModification::create({&d_targetJoints}))
        ;
        installTask("InitDriver", std::bind(&UrRobotDriver::initialise,this,std::placeholders::_1))
        .addRequirements(core::TaskRequirement_Connected::create({&d_targetJoints}))
        .addInputs(core::TaskInput_OnTaskValidation::create())
        ;
    }

    virtual ~UrRobotDriver() {}

    void execute(core::TaskEvent * ev) {
        std::cerr << "execute" << std::endl;
    }

    void initialise(core::TaskEvent * ev) {
        //urcl::UrDriver() ur_driver;
        //std::vector<hardware_interface::CommandInterface> cmd_int = UR_interface.export_command_interfaces();
        std::cerr << "test" <<std::endl;
    }

};


}
