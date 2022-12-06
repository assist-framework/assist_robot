 #pragma once

#include <ros2/robot/ToolBox.h>
//#include <ros2/flow/data/DataCallback.h>

namespace ros2::robot {

class RobotInterface
{

public:

	RobotInterface(){};
	virtual ~RobotInterface(){};

	virtual double getJoint(int i)  const = 0;

	virtual Joints getJoints()  const = 0;

	virtual Rigid getEEF( ) const = 0;

	virtual bool setJoint(int i, double val) = 0;

	virtual bool setJoints(const Joints& q) = 0;

	virtual unsigned size() const = 0 ;

	virtual Rigid directModel(const Joints& q) const  = 0;

	virtual bool inverseModel(const Rigid & q,  Joints& joints) const  = 0;

	virtual Rigid getLinkTransformation(unsigned i, double q) const = 0;

	friend inline std::istream& operator >> ( std::istream& in, RobotInterface & rob )
	{ return in; }

	friend inline std::ostream& operator << (std::ostream& out, const RobotInterface & rob)
	{ return out; }

	Joints m_configuration;

};


#if __cplusplus >= 202002L
	template<KINEMATIC_MODEL MODEL>
#else
	template<class MODEL>
#endif
class TRobotInterface : public RobotInterface {
public:


	TRobotInterface()
	{
		m_configuration.resize(MODEL::size(),0.0);
	}

	virtual double getJoint(int i) const override {return m_configuration[i];};

	virtual Joints getJoints()  const override { return m_configuration; }

	virtual Rigid getEEF( ) const override  { return directModel(getJoints()); }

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
        return ros2::robot::directModel<MODEL>(q);
    }

	virtual Rigid getLinkTransformation(unsigned i, double q) const override
	{
		return ros2::robot::getLinkTransformation<MODEL>(i,q);
    }

	virtual bool inverseModel(const Rigid & q,  Joints& joints) const override
	{
		Joints startPos = m_configuration;

		if(iterativeInverseModel<MODEL>(q.getCenter(), q.getOrientation(), startPos, bJoints(7,true),Vec6b(true,true,true,true,true,true),Joints(7,0.001), 100, 0.001, 0.0001))
		{
			joints = std::vector<double>(startPos.begin(),startPos.end());
			return true;
		}
		joints = m_configuration;
		return false;
	}

	ros2::robot::TRobotInterface<MODEL>& operator=(const ros2::robot::TRobotInterface<MODEL>& in)
	{
		this->m_configuration = in.m_configuration;
		return *this;
	}

	friend inline std::istream& operator >> ( std::istream& in, TRobotInterface<MODEL> & rob )
	{
		unsigned id =0;
		std::vector<double> jointTemp(rob.size());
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
		out<<rob.m_configuration;
		return out;
	}



};

}
