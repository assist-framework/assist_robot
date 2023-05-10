#pragma once

#include <math.h>
#include <assist/robot/data/RobotInterface.h>

namespace assist::robot {

struct RigidModel {

	static constexpr unsigned size() { return 6; }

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
		this->m_configuration << 0,0,0,0,0,0;
	}


	virtual Rigid getLinkTransformation(unsigned i, double q) const override final
	{
		return Rigid();
	}

	virtual Rigid directModel( const Joints&  q ) const override final
	{
        if(q.size()!=RigidModel::size()) return Rigid();

		return Rigid(Vector3(q[0],q[1],q[2]), Quat::fromEuler(q[3],q[4],q[5]));
	}

	virtual bool inverseModel(const Rigid & q,  Joints& joints) const override final
	{
		joints.resize(6);
        Vec3d eul = q.getOrientation().toEulerVector();

		for (unsigned j = 0; j < 6; ++j)
			joints[j] = (j<3 ? q[j] : eul[j - 3]);

		return true;
	}
};




}

