#pragma once

#include <math.h>
#include <assist/robot/data/RobotInterface.h>

namespace assist::robot {

struct RigidModel {

	static constexpr unsigned size() { return 7; }

	static constexpr bool isModified() { return false; }

	static constexpr double getTheta(double i) { return 0; }

	static constexpr double getAlpha(int i) { return 0; }

	static constexpr double getOffset(int i) { return 0; }

	static constexpr double getLength(int i){ return 0; }

	static constexpr double getMinValues(int i) { return -INFINITY; }

	static constexpr double getMaxValues(int i) { return +INFINITY; }

};

class RigidRobot : public TRobotInterface<RigidModel>
{
public:
	RigidRobot()
	{
		this->m_configuration << 0,0,0,0,0,0,1;
	}

	virtual bool setJoint(int i, double val) override
	{
		if(i>=RigidModel::size()) return false;

		m_configuration[i] = val;
		if(i>2) //If we modify the Quat
		{
			Quat temp(m_configuration[3], m_configuration[4], m_configuration[5], m_configuration[6]);
			temp.normalize();
			for (unsigned j = 0; j < 4; ++j)
				m_configuration[j+3] = temp[j];
		}
		return true;

	}

	virtual bool setJoints(const Joints& in) override
	{
		if(in.size()!=RigidModel::size()) return false;

		Quat temp(in[3], in[4], in[5], in[6]);
		temp.normalize();

		for(unsigned i=0; i< 3; ++i)
			m_configuration[i] = in[i];

		for(unsigned i=0; i<4; ++i)
			m_configuration[i+3] = temp[i];

		return true;
	}


	virtual Rigid getLinkTransformation(unsigned i, double q) const override final
	{
		return Rigid();
	}

	virtual Rigid directModel( const Joints&  q ) const override final
	{
		if(q.size()!=7)
			return Rigid();
		return Rigid(Vector3(q[0],q[1],q[2]), Quat(q[3],q[4],q[5],q[6]));
	}

	virtual bool inverseModel(const Rigid & q,  Joints& joints) const override final
	{
		joints.resize(7);
		for (unsigned j = 0; j < 7; ++j)
			joints[j] = q[j];
		return true;
	}
};




}

