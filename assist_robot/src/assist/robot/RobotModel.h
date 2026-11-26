 #pragma once

#include <assist/robot/ToolBox.h>
#include <assist/core/model/Base.h>
#include <assist/core/model/links/DataLinks.h>

#include <cstddef>
#include <string>
#include <algorithm>
#include <tuple>
#include <vector>

namespace assist::robot {

// settings of RobotModel::dampedLeastSquares
struct DlsOptions {
    double rotWeight = 100.0;        // mm per rad, to mix position and orientation errors
    double damping = 1.0;            // mm, damping of the least squares near singularities
    double maxStep = 0.2;            // rad, largest joint motion per iteration
    double translationError = 0.02;  // mm
    double rotationError = 1e-4;     // rad
    unsigned maxIterations = 100;
    bool useLimits = true;           // keep the joints inside getJointLimit, can get stuck against a limit
};

class RobotModel {
public:

    virtual unsigned size() const = 0;

    virtual Rigid directModel(const RobotJoints& q) const = 0;

    virtual Rigid getLinkTransformation(unsigned , double ) const = 0;

    virtual std::tuple<double,double> getJointLimit(int ) const = 0;

    virtual unsigned nbBodies() const { return size() + 1; }

    // angles of the model from the raw values of the driver (identity by default)
    virtual std::vector<double> thetas(double const* q, size_t s) const { return {q, q + s}; }
    std::vector<double> thetas(const std::vector<double> & q) const { return thetas(q.data(), q.size()); }

    // transformation to apply to the vertices of the mesh k, which are written in the convention of the model
    virtual Rigid body(unsigned k, const std::vector<double> & theta) const {
        Rigid T(Vec3d(0, 0, 0), Quat(0, 0, 0, 1));
        for (unsigned i = 0; i < k && i < size() && i < theta.size(); i++) T *= getLinkTransformation(i, theta[i]);
        return T;
    }

    // axis of the joint i, in the frame of the base (for a jacobian): z of the frame before the link i by default
    struct JointAxis { Vec3d origin, direction; };
    virtual JointAxis jointAxis(unsigned i, const std::vector<double> & theta) const {
        const Rigid T = body(i, theta);
        return {T.getCenter(), T.getOrientation().rotate(Vec3d(0, 0, 1))};
    }

    // inverse model, default method of the model. A model with a closed form overrides it.
    virtual bool inverseModel(const Rigid & target, RobotJoints & q) const { return dampedLeastSquares(target, q); }

    // methods of IkFactory accepted by this model, the first one is its default
    virtual std::vector<std::string> ikMethods() const { return {"dls", "dls_free"}; }

    // damped least squares, in the convention of directModel: q is the starting point (the solution stays near it),
    // then the solution. false: target not reached (q is the closest found).
    bool dampedLeastSquares(const Rigid & target, RobotJoints & q, const DlsOptions & options = {}) const {
        const unsigned n = size();
        if ((unsigned) q.size() != n) q = RobotJoints(Eigen::VectorXd::Zero(n));
        std::vector<double> theta(n);
        for (unsigned iteration = 0; iteration < options.maxIterations; iteration++) {
            for (unsigned i = 0; i < n; i++) theta[i] = q[i];
            const Rigid T = directModel(q);
            const Vec3d dp = target.getCenter() - T.getCenter();
            Quat d = target.getOrientation() * T.getOrientation().inverse();
            d.normalize();
            const Vec3d dr = d.quatToRotationVector();
            if (dp.norm() < options.translationError && dr.norm() < options.rotationError) return true;

            Eigen::MatrixXd J(6, n);
            for (unsigned i = 0; i < n; i++) {
                const JointAxis a = jointAxis(i, theta);
                const Vec3d v = cross(a.direction, T.getCenter() - a.origin);
                for (unsigned k = 0; k < 3; k++) {
                    J(k, i) = v[k];
                    J(3 + k, i) = options.rotWeight * a.direction[k];
                }
            }
            Eigen::Matrix<double, 6, 1> e;
            for (unsigned k = 0; k < 3; k++) {
                e(k) = dp[k];
                e(3 + k) = options.rotWeight * dr[k];
            }
            const Eigen::MatrixXd A = J * J.transpose() + options.damping * options.damping * Eigen::MatrixXd::Identity(6, 6);
            Eigen::VectorXd dq = J.transpose() * A.ldlt().solve(e);
            const double largest = dq.cwiseAbs().maxCoeff();
            if (largest > options.maxStep) dq *= options.maxStep / largest;
            for (unsigned i = 0; i < n; i++) {
                const auto [min, max] = getJointLimit(i);
                q[i] = options.useLimits ? std::clamp(q[i] + dq(i), min, max) : q[i] + dq(i);
            }
        }
        return false;
    }

    friend inline std::istream& operator >> ( std::istream& in, RobotModel & )
    { return in; }

    friend inline std::ostream& operator << (std::ostream& out, const RobotModel & )
    { return out; }

};

class InversibleRobot : public RobotModel {
public:

    virtual bool inverseModel(const Rigid & , RobotJoints&) const override = 0;
    std::vector<std::string> ikMethods() const override { return {"analytic", "dls", "dls_free"}; }
};


template<class MODEL>
class TRobotModel : public RobotModel {
public:

    unsigned size() const override { return MODEL::size(); }

    Rigid directModel(const RobotJoints& q) const override {
        return assist::robot::directModel<MODEL>(q);
    }

    Rigid getLinkTransformation(unsigned i, double q) const override {
        return assist::robot::getLinkTransformation<MODEL>(i,q);
    }

    std::tuple<double,double> getJointLimit(int i) const override {
		return std::make_tuple(MODEL::getMinValues(i),MODEL::getMaxValues(i));
	}
};

template<class MODEL>
class TInversibleRobot : public InversibleRobot {
public:
    unsigned size() const override { return MODEL::size(); }

    Rigid directModel(const RobotJoints& q) const override {
        return assist::robot::directModel<MODEL>(q);
    }

    Rigid getLinkTransformation(unsigned i, double q) const override {
        return assist::robot::getLinkTransformation<MODEL>(i,q);
    }

    std::tuple<double,double> getJointLimit(int i) const override {
        return std::make_tuple(MODEL::getMinValues(i),MODEL::getMaxValues(i));
    }
};



}
