#pragma once

#include <assist/core/model/nodes/SimpleTaskNode.h>
#include <assist/haptics/EndEffectorProvider.h>
#include <assist/robot/RobotModel.h>
#include <assist/robot/kinematics/IkSolver.h>

#include <algorithm>
#include <iostream>
#include <memory>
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
        if (!m_solver || p_ikMethod.getValue() != m_requestedMethod) selectMethod(p_ikMethod.getValue());
        return m_solver && m_solver->solve(get_model(), target, q);
    }

private:
    std::string m_requestedMethod;
    std::unique_ptr<ik::IkSolver> m_solver;

    // an unknown method is refused: the previous one stays, or the default of the model at the first call
    void selectMethod(const std::string & requested) {
        m_requestedMethod = requested;
        const std::vector<std::string> methods = get_model().ikMethods();
        if (methods.empty()) return;
        std::string method = requested.empty() ? methods.front() : requested;
        if (std::find(methods.begin(), methods.end(), method) == methods.end()) {
            std::cerr << "[Robot] ik_method \"" << requested << "\" not accepted by this model, available:";
            for (const std::string & m : methods) std::cerr << " " << m;
            std::cerr << std::endl;
            if (m_solver) return;
            method = methods.front();
        }
        m_solver = ik::IkFactory::create(method);
        if (!m_solver) std::cerr << "[Robot] ik_method \"" << method << "\" is not registered, is assist_robot loaded?" << std::endl;
    }
};

} // namespace assist::robot 
