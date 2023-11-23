#pragma once

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmaybe-uninitialized"
#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#pragma GCC diagnostic pop


#include <assist/core/type/RigidTypes.h>
#include <assist/core/type/vector.h>
#include <concepts>
#include <iomanip>


namespace assist::robot::transform {


    class RobotTransform : public Mat4x4d {
    public:

        friend inline std::istream& operator >> ( std::istream& in, RobotTransform & rob) {
    //        std::vector<double> joint_tmp;
    //        while (!in.eof()) {
    //            double v;
    //            in>>v;

    //            if(!in.fail())
    //                joint_tmp.push_back(v);
    //            else break;
    //        }

    //        rob.resize(joint_tmp.size());
    //        for (unsigned i=0;i<joint_tmp.size();i++) rob[i] = joint_tmp[i];

            return in;
        }

        friend inline std::ostream& operator << (std::ostream& out, const RobotTransform & rob) {
    //        for (unsigned i=0;i<rob.size();i++)
    //        {
    //            out << rob[i] ;
    //            if(i<(rob.size()-1))
    //                out << " ";
    //        }
            return out;
        }
    };


}

namespace assist::robot {

    typedef transform::RobotTransform RobotTransform;

    class RobotJoints : public Eigen::VectorXd {
    public:

        RobotJoints() : Eigen::VectorXd() {}

        RobotJoints(Eigen::VectorXd x) : Eigen::VectorXd(x) {}

        void operator=(Eigen::VectorXd & x) { *this = x; }

//        operator Eigen::VectorXd() const { return *this; }

        friend inline std::istream& operator >> ( std::istream& in, RobotJoints & rob) {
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

        friend inline std::ostream& operator << (std::ostream& out, const RobotJoints & rob) {
            for (unsigned i=0;i<rob.size();i++) {
                out << rob[i] ;

                if(i<(rob.size()-1)) out << " ";
            }
            return out;
        }
    };

	typedef typename Eigen::VectorX<bool> bJoints;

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


	template<class MODEL>
	Rigid getLinkTransformation(unsigned i, double q)
	{
		double theta = MODEL::getTheta(i);
		double alpha = MODEL::getAlpha(i);
		double offset = MODEL::getOffset(i);
		double length = MODEL::getLength(i);

//		const double dh_ct = cos(theta);
//		const double dh_st = sin(theta);
		const double dh_ca = cos(alpha);
		const double dh_sa = sin(alpha);
		const double dh_a = offset;
		const double dh_d = length;

		const double ct = cos(theta + q);
		const double st = sin(theta + q);

		Mat3x3d M;
		Vector3 position;

		if (! MODEL::isModified())
		{ //// THIS IS THE NORMAL VERSION OF DH
			M(0,0) =  ct;
			M(0,1) = -st*dh_ca;
			M(0,2) =  st*dh_sa;

			M(1,0) =  st;
			M(1,1) =  ct*dh_ca;
			M(1,2) = -ct*dh_sa;

			M(2,0) =  0;
			M(2,1) =  dh_sa;
			M(2,2) =  dh_ca;

			position[0] =  dh_d*ct;
			position[1] =  dh_d*st;
			position[2] =  dh_a;
		}
		else
		{ //// THIS IS THE MODIFIED VERSION OF DH

			M(0,0) =   ct ;
			M(0,1) =  -st;
			M(0,2) =  0;

			M(1,0) =  dh_ca * st;
			M(1,1) =  dh_ca * ct;
			M(1,2) = -dh_sa;

			M(2,0) = dh_sa * st;
			M(2,1) = dh_sa * ct;
			M(2,2) = dh_ca;

            position[0] = dh_a;
            position[1] = -dh_d * dh_sa;
            position[2] = dh_d * dh_ca;
		}

		Quat orientation;
		orientation.fromMatrix(M);

		return Rigid(position,orientation);
	}

	template<class MODEL>
    Rigid directModel(const RobotJoints & q)
	{
		Rigid T = Rigid(Vector3(0,0,0), Quat(0,0,0,1));
		for (unsigned i = 0; i < MODEL::size(); i++)
			T *= getLinkTransformation<MODEL>(i,q[i]);
		return T;
	}



}

