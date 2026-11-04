#pragma once

#include <assist/core/model/nodes/SimpleTaskNode.h>
#include <assist/haptics/EndEffectorProvider.h>
#include <assist/robot/RobotModel.h>
#include <assist/robot/kinematics/IkSolver.h>

#include <string>

namespace assist::robot {

class Robot : public virtual haptics::EndEffectorProvider {
public:
    DataOut<std::vector<double>> d_joints;
    Params<std::string> p_ikMethod;

    Robot() : d_joints(_init("joints","Raw joint values given by the driver of the device"))
            , p_ikMethod(_init(std::string(), "ik_method", "Method of inverse kinematics, among the ones of the model. Empty: its default"))
    {}

    /// The kinematic model of the robot, defined by each device
    virtual const RobotModel & get_model() const = 0;

    /// Inverse kinematics with the method chosen by ik_method. q: the starting joints in the convention of the model, then the solution
    bool inverse(const Rigid & target, RobotJoints & q) {
        return m_ik.solve(p_ikMethod.getValue(), get_model(), target, q);
    }

private:
    ik::IkMethodChoice m_ik;
};

} // namespace assist::robot 
