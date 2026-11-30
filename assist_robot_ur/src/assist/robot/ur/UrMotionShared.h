#pragma once

#include <assist/core/model/links/Params.h>
#include <assist/core/model/links/DataLinks.h>
#include <assist/core/type/RigidTypes.h>
#include <assist/robot/ur/UrRobotShared.h>

#include <functional>
#include <string>

namespace assist::robot::ur {

/*!
* \brief Access to the motion parameters and states of a UrRobot block, for its Motion tab (plugin assist_robot_ur_imgui)
*
* Filled by UrRobot and cleared when the block is deleted (`alive` = false). Used only in the main thread.
*/
struct UrMotionShared {
    bool alive = false;

    Setting<bool> * active = nullptr;
    Setting<std::string> * robotIp = nullptr;
    Setting<std::string> * scriptFile = nullptr;
    Setting<bool> * continuous = nullptr;
    Setting<bool> * linear = nullptr;
    Setting<double> * jointSpeed = nullptr;
    Setting<double> * jointAcceleration = nullptr;
    Setting<double> * toolSpeed = nullptr;
    Setting<double> * toolAcceleration = nullptr;
    Setting<double> * streamSpeed = nullptr;
    Setting<double> * streamAcceleration = nullptr;
    Setting<double> * startTolerance = nullptr;
    Setting<double> * streamRotSpeed = nullptr;
    Setting<double> * startRotTolerance = nullptr;
    Setting<bool> * relative = nullptr;
    Setting<bool> * positionOnly = nullptr;
    Setting<bool> * robotIk = nullptr;
    Setting<bool> * record = nullptr;
    Setting<double> * jointLimitRatio = nullptr;
    double maxJointLimitRatio = 0.9;
    std::function<std::string()> warning;                  // message about the following (empty if none)

    core::DataLinkIn<Rigid> * targetPose = nullptr;

    std::function<bool()> ready;
    std::function<bool()> moving;
    std::function<bool()> following;
    std::function<bool()> lastSucceeded;

    // limits applied by the block whatever the parameters
    double maxJointSpeed = 0.0, maxToolSpeed = 0.0, maxToolAcceleration = 1000.0;
    double maxStreamSpeed = 0.0, maxStreamAcceleration = 0.0, maxStartTolerance = 0.0;
    double maxStreamRotSpeed = 0.0, maxStartRotTolerance = 0.0;

    std::function<void()> go;     // point to point: one motion, continuous: starts the following
    std::function<void()> stop;   // cancels the motion or stops the following

    // force sensor
    core::Params<bool> * zeroForceOnFollow = nullptr;
    std::function<void()> zeroForce;   // zero of the force sensor, at the next package of the robot
};

} // namespace assist::robot::ur
