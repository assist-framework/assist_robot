#pragma once

#include <assist/core/model/nodes/SimpleTaskNode.h>

namespace assist::robot {

class Robot : public virtual core::SimpleTaskNode {
public:
    DataOut<std::vector<double>> d_joints;

    Robot() : d_joints(_init("joints","Raw joint values given by the driver of the device"))
    {}
};

} // namespace assist::robot 