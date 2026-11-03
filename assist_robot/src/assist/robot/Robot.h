#pragma once

#include <assist/core/model/nodes/SimpleTaskNode.h>
#include <assist/haptics/EndEffectorProvider.h>
#include <assist/robot/RobotModel.h>

namespace assist::robot {

class Robot : public virtual haptics::EndEffectorProvider {
public:
    DataOut<std::vector<double>> d_joints;

    Robot() : d_joints(_init("joints","Raw joint values given by the driver of the device"))
    {}

    /// The kinematic model of the robot, defined by each device
    virtual const RobotModel & get_model() const = 0;
};

} // namespace assist::robot 