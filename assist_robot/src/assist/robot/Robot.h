#pragma once

#include <assist/core/model/nodes/SimpleTaskNode.h>
#include <assist/haptics/EndEffectorProvider.h>
#include <assist/robot/RobotModel.h>
#include <assist/robot/kinematics/IkSolver.h>

#include <string>

namespace assist::robot {

class Robot : public virtual haptics::EndEffectorProvider {
public:
    /// Output giving get_model() to the input "model" of the kinematics nodes: it holds no value
    struct NoValue {};
    class ModelOut : public DataOut<NoValue> {
    public:
        ModelOut(const core::InitLinkDefault<NoValue> & init, const Robot * robot)
        : core::BaseDataOut(init), core::DataValueString<NoValue>(""), DataOut<NoValue>(init), m_robot(robot) {}
        const std::type_info & getDataTypeInfo() const override { return typeid(RobotModel); }
        const void * getValueVoid() const override { return &m_robot->get_model(); }
    private:
        const Robot * m_robot;
    };

    DataOut<std::vector<double>> d_joints;
    ModelOut d_model;
    Params<core::ListOption<std::string>> p_ikMethod;

    Robot() : d_joints(_init("joints","Joint values in the convention of the model"))
            , d_model(_init("model", "Kinematic model of the robot, to link to the kinematics nodes"), this)
            , p_ikMethod(_init("ik_method", "Method of inverse kinematics, among the ones of the model. The first one is its default"))
    {}

    /// The kinematic model of the robot, defined by each device
    virtual const RobotModel & get_model() const = 0;

    /// Fills the choices of ik_method
    void init() override {
        ik::setIkChoices(p_ikMethod.beginEdit(), get_model());
        p_ikMethod.endEdit();
    }

    /// Inverse kinematics with the method chosen by ik_method. q: the starting joints in the convention of the model, then the solution
    bool inverse(const Rigid & target, RobotJoints & q) {
        return m_ik.solve(p_ikMethod.getValue().toString(), get_model(), target, q);
    }

private:
    ik::IkMethodChoice m_ik;
};

} // namespace assist::robot 
