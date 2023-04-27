 #pragma once

#include <assist/robot/ToolBox.h>
//#include <assist/core/data/DataCallback.h>

namespace assist::robot {

class RobotInterface
{

public:

	RobotInterface() = default;
	virtual ~RobotInterface() = default;

    virtual double getJoint(int i) const {return m_configuration[i];}

    virtual Joints getJoints() const { return m_configuration; }

    virtual Rigid getEEF( ) const { return directModel(getJoints()); }

    virtual bool setJoint(int , double ) {return false;}

    virtual bool setJoints(const Joints& ) {return false;}

	virtual unsigned size() const {return 0;};


    virtual std::tuple<double,double> getJointLimit(int ) const
	{
		return std::make_tuple(-INFINITY,+INFINITY);
	}

    virtual Rigid directModel(const Joints& ) const  {return Rigid();}

    virtual bool inverseModel(const Rigid & ,  Joints& joints) const {return false;}

    virtual Rigid getLinkTransformation(unsigned , double ) const  {return Rigid();}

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
class TRobotInterface : public RobotInterface {
public:

	typedef TMODEL MODEL;

	TRobotInterface()
	{
		m_configuration = Joints(MODEL::size());
	}




	virtual bool setJoint(int i, double val) override
	{
		if(i>=MODEL::size()) return false;

		m_configuration[i] = val;
		return true;

	};

	virtual bool setJoints(const Joints& in) override
	{
		if(in.size()!=MODEL::size()) return false;

		std::copy(in.cbegin(), in.cend(),m_configuration.begin());

		return true;
	}

	virtual unsigned size() const override { return MODEL::size(); } ;

	virtual Rigid directModel(const Joints& q) const override
	{
        return assist::robot::directModel<MODEL>(q);
    }

	virtual Rigid getLinkTransformation(unsigned i, double q) const override
	{
		return assist::robot::getLinkTransformation<MODEL>(i,q);
    }

	virtual bool inverseModel(const Rigid & q,  Joints& joints) const override
	{
		Joints startPos = m_configuration;
		bJoints targetDofs = Eigen::VectorX<bool>::Ones(size());
		Joints d_x = Eigen::VectorXd::Ones(size())*0.001;

		if(iterativeInverseModel<MODEL>(q.getCenter(), q.getOrientation(), startPos, targetDofs,Vec6b(true,true,true,true,true,true),d_x, 100, 0.001, 0.0001))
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
