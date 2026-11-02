#pragma once

#include <assist/core/model/links/Params.h>
#include <assist/core/model/links/DataLinks.h>
#include <assist/core/type/RigidTypes.h>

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

    core::Params<bool> * active = nullptr;
    core::Params<std::string> * robotIp = nullptr;
    core::Params<std::string> * scriptFile = nullptr;
    core::Params<bool> * continuous = nullptr;
    core::Params<bool> * linear = nullptr;
    core::Params<double> * jointSpeed = nullptr;
    core::Params<double> * jointAcceleration = nullptr;
    core::Params<double> * toolSpeed = nullptr;
    core::Params<double> * toolAcceleration = nullptr;
    core::Params<double> * streamSpeed = nullptr;
    core::Params<double> * streamAcceleration = nullptr;
    core::Params<double> * startTolerance = nullptr;
    core::Params<double> * streamRotSpeed = nullptr;
    core::Params<double> * startRotTolerance = nullptr;
    core::Params<bool> * relative = nullptr;
    core::Params<bool> * positionOnly = nullptr;
    std::function<int()> sync;                             // last sync signal: -1 none, 0 pause, 1 resume
    core::Params<double> * jointLimitRatio = nullptr;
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
