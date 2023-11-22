 #pragma once

#include <assist/robot/ToolBox.h>
#include <assist/core/model/Base.h>
#include <assist/core/model/links/Params.h>
//#include <assist/core/data/DataCallback.h>

namespace assist::robot {

class RobotInterface
{

public:

	RobotInterface() = default;
	virtual ~RobotInterface() = default;

    virtual double getJoint(int i) const {return m_configuration[i];}

    virtual Joints getJoints() const { return m_configuration; }

    virtual Rigid getEEF( ) const { return this->directModel(getJoints()); }

    virtual bool setJoint(int , double ) {return false;}

    virtual bool setJoints(const Joints& ) {return false;}

    virtual unsigned size() const {return 0;}

    virtual std::tuple<double,double> getJointLimit(int ) const
	{
		return std::make_tuple(-INFINITY,+INFINITY);
	}

    virtual Rigid directModel(const Joints& ) const  {return Rigid();}

    virtual bool inverseModel(const Rigid & ,  Joints& ) const {return false;}

    virtual Rigid getLinkTransformation(unsigned , double ) const  {return Rigid();}

    virtual Rigid getBasePosition() const {return Rigid();}


    friend inline std::istream& operator >> ( std::istream& in, RobotInterface & )
	{ return in; }

    friend inline std::ostream& operator << (std::ostream& out, const RobotInterface & )
	{ return out; }

    Joints m_configuration;

};


#if __cplusplus >= 202002L
    template<KINEMATIC_MODEL TMODEL>
#else
    template<class TMODEL>
#endif
class TRobotInterface : public RobotInterface, public core::ParametricContainer {
public:

	typedef TMODEL MODEL;

    core::Params<Rigid> p_robotBase;
    core::Params<double> p_scale;


    TRobotInterface()
    : p_robotBase(initParams(&p_robotBase,"robotBase","Registration of the robot base"))
    , p_scale(initParams(&p_scale,1.0,"scale","Registration of the robot base"))
	{
		m_configuration = Joints(MODEL::size());
	}




    virtual bool setJoint(int i, double val) override
	{
        if((unsigned) i>=MODEL::size()) return false;

		m_configuration[i] = val;
		return true;

	};

	virtual bool setJoints(const Joints& in) override
	{
		if(in.size()!=MODEL::size()) return false;

		std::copy(in.cbegin(), in.cend(),m_configuration.begin());

		return true;
	}

    virtual unsigned size() const override { return MODEL::size(); }

	virtual Rigid directModel(const Joints& q) const override
	{
		Rigid Direct = assist::robot::directModel<MODEL>(q);
		Direct.getCenter() = Direct.getCenter()* p_scale.getValue();
		return  p_robotBase.getValue() * Direct;
    }

    virtual Rigid getBasePosition() const override
    {
        return p_robotBase.getValue();
    }

	virtual Rigid getLinkTransformation(unsigned i, double q) const override
	{
		Rigid R = assist::robot::getLinkTransformation<MODEL>(i,q);
		R.getCenter() = R.getCenter()* p_scale.getValue();
		return  R;
    }

	virtual bool inverseModel(const Rigid & q,  Joints& joints) const override
	{
		Joints startPos = m_configuration;
		bJoints targetDofs = Eigen::VectorX<bool>::Ones(size());
		Joints d_x = Eigen::VectorXd::Ones(size())*0.001;

        Rigid registeredQ;
        registeredQ.fromMatrix(p_robotBase.getValue().transform().inverted() * q.transform());
        registeredQ = Rigid(registeredQ.getCenter() * (1.0/ p_scale.getValue()),registeredQ.getOrientation());
		if(iterativeInverseModel<MODEL>(registeredQ.getCenter(), registeredQ.getOrientation(), startPos, targetDofs,Vec6b(true,true,true,true,true,true),d_x, 100, 0.001, 0.0001))
		{
			joints = startPos;
			return true;
		}
		joints = m_configuration;
		return false;
	}

	virtual std::tuple<double,double> getJointLimit(int i) const override
	{
		return std::make_tuple(MODEL::getMinValues(i),MODEL::getMaxValues(i));
	}

	assist::robot::TRobotInterface<MODEL>& operator=(const assist::robot::TRobotInterface<MODEL>& in)
	{
		this->m_configuration = in.m_configuration;
		return *this;
	}

	friend inline std::istream& operator >> ( std::istream& in, TRobotInterface<MODEL> & rob )
	{
		unsigned id =0;
		Joints jointTemp(rob.size());
		while((!in.eof()) && (id < rob.size()))
		{
			in>>jointTemp[id];
			++id;
		}

		if(id == rob.size()) rob.setJoints(jointTemp);
		return in;
	}

	friend inline std::ostream& operator << (std::ostream& out, const TRobotInterface<MODEL> & rob)
	{
		for (unsigned i=0;i<rob.getJoints().size();i++)
		{
			out << rob.getJoints()[i] ;
			if(i<(rob.getJoints().size()-1))
				out << " ";
		}
		return out;
	}



};

}
