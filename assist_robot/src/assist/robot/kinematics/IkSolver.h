#pragma once

#include <assist/robot/RobotModel.h>

#include <functional>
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

} // namespace assist::robot::ik
