#pragma once

#include <assist/robot/RobotModel.h>
#include <assist/core/type/DataListOption.h>

#include <algorithm>
#include <functional>
#include <iostream>
#include <map>
#include <memory>
#include <string>

namespace assist::robot::ik {

// A method of inverse kinematics. q: the starting joints, then the solution. false: target not reached.
class IkSolver {
public:
    virtual ~IkSolver() = default;
    virtual bool solve(const RobotModel & model, const Rigid & target, RobotJoints & q) const = 0;
};

// the closed form of the model
class Analytic : public IkSolver {
public:
    bool solve(const RobotModel & model, const Rigid & target, RobotJoints & q) const override {
        return model.inverseModel(target, q);
    }
};

class DampedLeastSquares : public IkSolver {
public:
    DlsOptions options;
    bool solve(const RobotModel & model, const Rigid & target, RobotJoints & q) const override {
        return model.dampedLeastSquares(target, q, options);
    }
};

// without the limits of the model: cannot get stuck against a limit, the joints can leave the real range
class DampedLeastSquaresFree : public DampedLeastSquares {
public:
    DampedLeastSquaresFree() { options.useLimits = false; }
};

class IkFactory {
public:
    using Creator = std::function<std::unique_ptr<IkSolver>()>;

    static std::map<std::string, Creator> & methods() {
        static std::map<std::string, Creator> m;
        return m;
    }
    template<class T> static int add(const std::string & name) {
        methods()[name] = [] { return std::make_unique<T>(); };
        return 0;
    }
    static std::unique_ptr<IkSolver> create(const std::string & name) {
        const auto it = methods().find(name);
        return it == methods().end() ? nullptr : it->second();
    }
};

// The method chosen by a parameter, among the ones accepted by the model. Empty: the default of the model.
// An unknown method is refused: the previous one stays, or the default of the model at the first call.
class IkMethodChoice {
public:
    bool solve(const std::string & requested, const RobotModel & model, const Rigid & target, RobotJoints & q) {
        if (!m_solver || requested != m_requested || &model != m_model) select(requested, model);
        return m_solver && m_solver->solve(model, target, q);
    }

private:
    std::string m_requested;
    const RobotModel * m_model = nullptr;
    std::unique_ptr<IkSolver> m_solver;

    void select(const std::string & requested, const RobotModel & model) {
        if (&model != m_model) m_solver = nullptr;   // the previous method may not suit this model
        m_requested = requested;
        m_model = &model;
        const std::vector<std::string> methods = model.ikMethods();
        if (methods.empty()) return;
        std::string method = requested.empty() ? methods.front() : requested;
        if (std::find(methods.begin(), methods.end(), method) == methods.end()) {
            std::cerr << "[Ik] method \"" << requested << "\" not accepted by this model, available:";
            for (const std::string & m : methods) std::cerr << " " << m;
            std::cerr << std::endl;
            if (m_solver) return;
            method = methods.front();
        }
        m_solver = IkFactory::create(method);
        if (!m_solver) std::cerr << "[Ik] method \"" << method << "\" is not registered, is assist_robot loaded?" << std::endl;
    }
};

// the choices of a parameter from the methods of a model: the selection stays if the model accepts it, else its default
inline void setIkChoices(core::ListOption<std::string> & choice, const RobotModel & model) {
    const std::string selected = choice.toString();
    const std::vector<std::string> methods = model.ikMethods();
    const auto it = std::find(methods.begin(), methods.end(), selected);
    if (it == methods.end() && !selected.empty())
        std::cerr << "[Ik] method \"" << selected << "\" not accepted by this model, its default is used" << std::endl;
    const unsigned index = it == methods.end() ? 0 : (unsigned) std::distance(methods.begin(), it);
    choice.getVector() = methods;
    choice.setSelectedIndex(index);
}

} // namespace assist::robot::ik
