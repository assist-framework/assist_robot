#include <assist/robot/ToolBox.h>
#include <assist/core/model/Base.h>
#include <assist/core/model/links/DataLinks.h>
#include <assist/core/ObjectFactory.h>
#include <assist/core/factory/TypeConvFactory.h>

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

int conv = assist::core::TypeConvFactory::RegisterConversion("")
.add<std::vector<double>,RobotJoints>([](const std::vector<double> *res,RobotJoints *data){
    //the joint order in ur_driver is strange
    data->resize(res->size());
    if(res->size()>1)
    {
        (*data)[0] = (*res)[res->size()-1];
        for (unsigned i=1; i< res->size(); i++){
            (*data)[i] = (*res)[i-1];
        }
    }})

.add<RobotJoints,std::vector<double>>([](const RobotJoints *res, std::vector<double> *data){

    data->resize(res->size());

    for (unsigned i=0; i< res->size(); i++)
    {
        (*data)[i] = (*res)[i];
    }
});


}


