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

template<class MODEL>
class TInversibleRobot : public InversibleRobot {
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

class Joint : public Eigen::VectorXd {
public:

    friend inline std::istream& operator >> ( std::istream& in, Joint & rob) {
        std::vector<double> joint_tmp;
        while (!in.eof()) {
            double v;
            in>>v;

            if(!in.fail())
                joint_tmp.push_back(v);
            else break;
        }

        rob.resize(joint_tmp.size());
        for (unsigned i=0;i<joint_tmp.size();i++) rob[i] = joint_tmp[i];

        return in;
    }

    friend inline std::ostream& operator << (std::ostream& out, const Joint & rob) {
        for (unsigned i=0;i<rob.size();i++)
        {
            out << rob[i] ;
            if(i<(rob.size()-1))
                out << " ";
        }
        return out;
    }
};

}
