#include <assist/robot/ToolBox.h>
#include <assist/core/model/Base.h>
#include <assist/core/model/links/Params.h>
#include <assist/core/ObjectFactory.h>

namespace assist::robot {

class RobotModel {
public:

    virtual unsigned size() const = 0;

    virtual Rigid directModel(const RobotJoints& q) const = 0;

    virtual Rigid getLinkTransformation(unsigned , double ) const = 0;

    virtual std::tuple<double,double> getJointLimit(int ) const = 0;

    friend inline std::istream& operator >> ( std::istream& in, RobotModel & )
    { return in; }

    friend inline std::ostream& operator << (std::ostream& out, const RobotModel & )
    { return out; }

};

class InversibleRobot : public RobotModel {
public:

    virtual bool inverseModel(const Rigid & , RobotJoints& ) const = 0;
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

    virtual std::tuple<double,double> getJointLimit(int i) const override {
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

    virtual std::tuple<double,double> getJointLimit(int i) const override {
        return std::make_tuple(MODEL::getMinValues(i),MODEL::getMaxValues(i));
    }
};

int DataRobotClass = assist::core::RegisterObject("DataRobotClass")
.add_data<RobotJoints>()
.add_data<transform::RobotTransform>();

}
