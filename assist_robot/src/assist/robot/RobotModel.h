 #pragma once

#include <assist/robot/ToolBox.h>
#include <assist/core/model/Base.h>
#include <assist/core/model/links/DataLinks.h>

#include <cstddef>
#include <tuple>
#include <vector>

namespace assist::robot {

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

    friend inline std::istream& operator >> ( std::istream& in, RobotModel & )
    { return in; }

    friend inline std::ostream& operator << (std::ostream& out, const RobotModel & )
    { return out; }

};

class InversibleRobot : public RobotModel {
public:

    virtual bool inverseModel(const Rigid & , RobotJoints&) const = 0;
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
