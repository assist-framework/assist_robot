#pragma once

#include <assist/core/model/links/Params.h>
#include <assist/core/model/links/DataOut.h>
#include <assist/core/model/links/DataLinks.h>
#include <assist/core/type/RigidTypes.h>
#include <assist/robot/ToolBox.h>

#include <functional>
#include <iostream>
#include <memory>
#include <string>

namespace assist::robot::ur {

/*!
* \brief Access to the parameters, inputs and outputs of a UrMove block, for its panel
*
* Filled by UrMove and cleared when the block is deleted (`alive` = false). Used only in the main thread.
*/
struct UrMoveShared {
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

    core::DataLinkIn<RobotJoints> * targetJoints = nullptr;
    core::DataLinkIn<Rigid> * targetPose = nullptr;

    core::DataOut<bool> * ready = nullptr;
    core::DataOut<bool> * moving = nullptr;
    core::DataOut<bool> * following = nullptr;
    core::DataOut<bool> * lastSucceeded = nullptr;

    // limits applied by the block whatever the parameters
    double maxJointSpeed = 0.0, maxToolSpeed = 0.0, maxStreamAcceleration = 0.0, maxStartTolerance = 0.0;

    std::function<void()> go;     // same as a signal on `go`
    std::function<void()> stop;   // cancels the motion or stops the following
};

/*!
* \class UrMovePanel
* \brief Output of UrMove displayed as a settings and command panel (plugin assist_robot_ur_imgui)
*/
class UrMovePanel {
public:
    static const char * getDescription() {
        return "Settings and command panel of a UrMove block (mode, speeds, targets, go and stop). "
               "Displayed by the widget of assist_robot_ur_imgui.";
    }

    UrMovePanel() = default;
    explicit UrMovePanel(std::shared_ptr<UrMoveShared> s) : m_shared(std::move(s)) {}

    UrMoveShared * shared() const { return (m_shared && m_shared->alive) ? m_shared.get() : nullptr; }

    friend inline std::istream & operator >> (std::istream & in, UrMovePanel &) { return in; }

    friend inline std::ostream & operator << (std::ostream & out, const UrMovePanel & p) {
        return out << (p.shared() ? "UrMove panel" : "not connected");
    }

private:
    std::shared_ptr<UrMoveShared> m_shared;
};

} // namespace assist::robot::ur
