#pragma once

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <assist/core/type/RigidTypes.h>
#include <assist/core/type/vector.h>
#include <concepts>
#include <iomanip>


namespace assist::robot
{
	typedef typename Eigen::VectorXd Joints;
	typedef typename Eigen::VectorX<bool> bJoints;

#if __cplusplus >= 202002L
	template<typename T>
	concept KINEMATIC_MODEL = requires(T /* x */)
	{
		//This is a concept. It sets requirements for the MODEL template that is used in the next section
		//This static class must contain the Denavit-Hartenberg parameters describing the robot kinematics.

		//This first requirement states that the class should implement a static method called size() that should strictly return
		//an unsigned : it's the nuber of DOF of the robot.
		{T::size()} 				-> std::same_as<unsigned>;
		//Return whether it is the modified version od DH or not
		{T::isModified()} 			-> std::same_as<bool>;
		//This next requirement states that the class should implement a static method called getTheta() that takes one argument
		//that in which an integer can be cast, and returns strictly a double
		{T::getTheta((int) 1)} 		-> std::same_as<double>;
		{T::getAlpha((int) 1)} 		-> std::same_as<double>;
		{T::getOffset((int) 1)} 	-> std::same_as<double>;
		{T::getLength((int) 1)} 	-> std::same_as<double>;
		{T::getMinValues((int) 1)} 	-> std::same_as<double>;
		{T::getMaxValues((int) 1)} 	-> std::same_as<double>;
	};
#endif


	inline double computeTranslationError(const Vector3 & v, const Vec6b & targetCartesianDof)
	{
		double t = 0.0;
		if (targetCartesianDof[0]) t += v[0] * v[0];
		if (targetCartesianDof[1]) t += v[1] * v[1];
		if (targetCartesianDof[2]) t += v[2] * v[2];
		return t;
	}

	inline double computeRotationError(const Quat & R, const Vec6b & targetCartesianDof)
	{
		Vector3 euler = R.toEulerVector();

		double error = 0.0;
		if (targetCartesianDof[3]) error += fabs(euler[0]);
		if (targetCartesianDof[4]) error += fabs(euler[1]);
		if (targetCartesianDof[5]) error += fabs(euler[2]);

		return error;
	}

	inline Eigen::VectorXd eigenVector(unsigned nbDofs, const Vector3 & T, const Quat & R, const Vec6b & targetCartesianDof)
	{
		int JLin = 0;
		for (unsigned i = 0; i < nbDofs; ++i) {
			if (targetCartesianDof[i]) JLin++;
		}

		Eigen::VectorXd Fx(JLin);

		int i0 = 0;
		if (targetCartesianDof[0]) Fx(i0++) = T[0];
		if (targetCartesianDof[1]) Fx(i0++) = T[1];
		if (targetCartesianDof[2]) Fx(i0++) = T[2];

		Vector3 euler = R.toEulerVector();

		if (targetCartesianDof[3]) Fx(i0++) = euler[0];
		if (targetCartesianDof[4]) Fx(i0++) = euler[1];
		if (targetCartesianDof[5]) Fx(i0++) = euler[2];

		return Fx;
	}

	inline Eigen::MatrixXd pinv(const Eigen::MatrixXd& J)
	{
		size_t non_redundant_dofs = std::min(J.rows(), J.cols());
		Eigen::JacobiSVD<Eigen::MatrixXd> svd;
		svd.compute(J, Eigen::ComputeThinU | Eigen::ComputeThinV);
		Eigen::MatrixXd sigma = Eigen::MatrixXd::Zero(non_redundant_dofs, non_redundant_dofs);
		for (size_t k = 0; k < non_redundant_dofs; k++) {
			if (svd.singularValues()[k] > 0.00001)
				sigma(k, k) = 1 / svd.singularValues()[k];
			else
				sigma(k, k) = 0;
		}

		Eigen::MatrixXd invJp = svd.matrixV() * sigma * svd.matrixU().transpose();

		return invJp;
	}


#if __cplusplus >= 202002L
	template<KINEMATIC_MODEL MODEL>
#else
	template<class MODEL>
#endif
	Rigid getLinkTransformation(unsigned i, double q)
	{
		double theta = MODEL::getTheta(i);
		double alpha = MODEL::getAlpha(i);
		double offset = MODEL::getOffset(i);
		double length = MODEL::getLength(i);

		const double dh_ct = cos(theta);
		const double dh_st = sin(theta);
		const double dh_ca = cos(alpha);
		const double dh_sa = sin(alpha);
		const double dh_a = offset;
		const double dh_d = length;

		const double ct = cos(q);
		const double st = sin(q);

		Mat3x3d M;
		Vector3 position;

		if (! MODEL::isModified())
		{ //// THIS IS THE NORMAL VERSION OF DH
			M(0,0) =  dh_ct*ct + (-dh_st*dh_ca)*st;
			M(0,1) = -dh_ct*st + (-dh_st*dh_ca)*ct;
			M(0,2) =  dh_st*dh_sa;

			M(1,0) =  dh_st*ct + (dh_ct*dh_ca)*st;
			M(1,1) = -dh_st*st + (dh_ct*dh_ca)*ct;
			M(1,2) = -dh_ct*dh_sa;

			M(2,0) =  0*ct + dh_sa*st;
			M(2,1) = -0*st + dh_sa*ct;
			M(2,2) =  dh_ca;

			position[0] =  dh_a*dh_ct;
			position[1] =  dh_a*dh_st;
			position[2] =  dh_d;
		}
		else
		{ //// THIS IS THE MODIFIED VERSION OF DH
			M(0,0) =   ct*dh_ct - st*dh_st;
			M(0,1) = -(st * dh_ct + dh_st*ct) * dh_ca;
			M(0,2) =  (st * dh_ct + dh_st*ct) * dh_sa;

			M(1,0) = st * dh_ct + dh_st*ct;
			M(1,1) =  (ct*dh_ct - st*dh_st) * dh_ca;
			M(1,2) = -(ct*dh_ct - st*dh_st) * dh_sa;

			M(2,0) = 0;
			M(2,1) = dh_sa;
			M(2,2) = dh_ca;

			position[0] = dh_d * (ct * dh_ct - st * dh_st);
			position[1] = dh_d * (st * dh_ct + dh_st * ct);
			position[2] = dh_a;
		}

		Quat orientation;
		orientation.fromMatrix(M);

		return Rigid(position,orientation);
	}

#if __cplusplus >= 202002L
	template<KINEMATIC_MODEL MODEL>
#else
	template<class MODEL>
#endif
	Rigid directModel(const Joints& q)
	{
		Rigid T = Rigid(Vector3(0,0,0), Quat(0,0,0,1));
		for (unsigned i = 0; i < MODEL::size(); i++)
			T *= getLinkTransformation<MODEL>(i,q[i]);
		return T;
	}

#if __cplusplus >= 202002L
	template<KINEMATIC_MODEL MODEL>
#else
	template<class MODEL>
#endif
	Eigen::MatrixXd jacobian( const Joints & q, const Vector3 & eePosition, const Quat & eeOrientation, const bJoints &jointDof,  const Vec6b &targetCartesianDof, const Joints &d_x)
	{

		int JLin = 0, JCol = 0;

		for (unsigned i = 0; i < MODEL::size(); ++i) {
			if (targetCartesianDof[i]) ++JLin;
			if (jointDof[i]) ++JCol;
		}
		Eigen::MatrixXd J(JLin, JCol);

		// End Effector
		Joints q2;
		for (unsigned i = 0; i < MODEL::size(); i++) q2[i] = q[i];

		//      double dx = 0.001;
		//      this->get_parameter("dx", dx);

		Quat invTargetOrientation = eeOrientation.inverse();

		// Loop to implement next column of J
		int j0 = 0;
		for (unsigned j = 0; j < MODEL::size(); ++j) {
			if (! jointDof[j]) continue;
			q2[j] += d_x[j];
			Rigid eeRigid = directModel<MODEL>(q2);
			Vector3 ee_pos  = eeRigid.getCenter();
			Quat ee_Quat = eeRigid.getOrientation();

			Vector3 trans_error = eePosition - ee_pos;
			Quat rot_error = ee_Quat * invTargetOrientation;

			Eigen::VectorXd jline = eigenVector(MODEL::size(),trans_error, rot_error,targetCartesianDof);

			for (int i = 0; i < JLin; ++i) {
				J(i, j0) = jline(i) / d_x[j];
			}

			q2[j] = q[j];
			++j0;
		}

		return J;
	}

#if __cplusplus >= 202002L
	template<KINEMATIC_MODEL MODEL>
#else
	template<class MODEL>
#endif
	bool iterativeInverseModel(const Vector3 & targetPosition, const Quat & targetOrientation, Joints &q,const bJoints &jointDof, const Vec6b &targetCartesianDof,const Joints &d_x, unsigned maxIt = 100, double translationError = 0.001, double rotationError = 0.0001)
	{

		Quat invTargetOrientation = targetOrientation.inverse();

		double tr_error,rotError;
		unsigned it = 0;
		while (it < maxIt)
		{
			for (unsigned i = 0; i < MODEL::size(); ++i)
			{
				if (q[i]<MODEL::getMinValues(i)) q[i]=MODEL::getMinValues(i);
				else if (q[i]>MODEL::getMaxValues(i)) q[i]=MODEL::getMaxValues(i);
			}


			Rigid eeRigid = directModel<MODEL>(q);
			Vector3 eePosition = eeRigid.getCenter();
			Quat eeOrientation = eeRigid.getOrientation();

			// Error calculations:
			Vector3 trError = targetPosition - eePosition;
			tr_error = trError.norm();
			Quat rot_error = eeOrientation * invTargetOrientation;

			//          std::cout << "OK R TranslationError = " << tr_error << "   rot Error = " << rotError << std::endl;
			//          std::cout << "Target Quat = " << targetOrientation << "   Robot Quat = " << eeOrientation << std::endl;
			//          std::cout << "QuatErr = " << rot_error << std::endl;

			rotError = computeRotationError(rot_error,targetCartesianDof);

			if (tr_error < translationError && rotError < rotationError)
			{
				std::cout << std::setprecision(4) << "converged q final:" << q << std::endl;
				return true;
			}

			// Jacobian Computation:
			Eigen::MatrixXd J    = jacobian<MODEL>(q, eePosition, eeOrientation,jointDof, targetCartesianDof, d_x);
			Eigen::MatrixXd invJ = pinv(J);

			// Problem Resolution
			Eigen::VectorXd Fx  = eigenVector(MODEL::size(),trError, rot_error,targetCartesianDof);
			Eigen::VectorXd mdq = invJ * Fx;  // mdq = -dq

			int disp = 0;
			for (unsigned i = 0; i < MODEL::size(); ++i)
			{
				if (targetCartesianDof[i])
				{
					q[i] -= mdq(disp++);
				}
			}
			it++;
		}

		// q = old_q;
		std::cout << "No convergence after " << it << " of iterations of inverse model, TranslationError = " << tr_error << "   rot Error = " << rotError << std::endl;
		return false;
	}






}

//Stream operator overloading
inline std::istream& operator>> ( std::istream& in, assist::robot::Joints & v )
{
	std::vector<double> tempVec;
	in >> tempVec;
	v = Eigen::Map<Eigen::VectorXd,0>(tempVec.data(),tempVec.size());
	return in;
}

inline std::ostream& operator<< ( std::ostream& out, const assist::robot::Joints & v )
{
	for (unsigned i=0;i<v.size();i++)
	{
		out << v[i] ;
		if(i<(v.size()-1))
			out << " ";
	}
	return out;
}
