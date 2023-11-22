 #pragma once

#include <assist/robot/ToolBox.h>
#include <assist/core/model/Base.h>
#include <assist/core/model/links/Params.h>
//#include <assist/core/data/DataCallback.h>

namespace assist::robot {

class RobotModel {
public:

    virtual unsigned size() const = 0;

    virtual Rigid directModel(const Joints& q) const = 0;

    virtual Rigid getLinkTransformation(unsigned , double ) const = 0;

    virtual std::tuple<double,double> getJointLimit(int ) const = 0;

    friend inline std::istream& operator >> ( std::istream& in, RobotModel & )
    { return in; }

    friend inline std::ostream& operator << (std::ostream& out, const RobotModel & )
    { return out; }

};

class InversibleRobot : public RobotModel {
public:

    virtual bool inverseModel(const Rigid & ,  Joints& ) const = 0;
};

template<class MODEL>
class TRobotModel : public RobotModel {
public:

    unsigned size() const override { return MODEL::size(); }

    Rigid directModel(const Joints& q) const override {
        return assist::robot::directModel<MODEL>(q);
    }

    Rigid getLinkTransformation(unsigned i, double q) const override {
        return assist::robot::getLinkTransformation<MODEL>(i,q);
    }

    virtual std::tuple<double,double> getJointLimit(int i) const override {
		return std::make_tuple(MODEL::getMinValues(i),MODEL::getMaxValues(i));
	}
};

//template<class MODEL>
//class TInverseRobotModel : public TRobotModel<MODEL>, public virtual InversibleRobot {
//public:

//    bool inverseModel(const Rigid & q,  Joints& joints) const override {
//        Joints startPos = m_configuration;
//        bJoints targetDofs = Eigen::VectorX<bool>::Ones(size());
//        Joints d_x = Eigen::VectorXd::Ones(size())*0.001;

//        if(iterativeInverseModel<MODEL>(q.getCenter(), q.getOrientation(), startPos, targetDofs,Vec6b(true,true,true,true,true,true),d_x, 100, 0.001, 0.0001)) {
//            joints = startPos;
//            return true;
//        }
//        joints = m_configuration;
//        return false;
//    }

//};

}
