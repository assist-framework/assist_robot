 #pragma once

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <ros2/flow/type/RigidTypes.h>
//#include <ros2/flow/data/DataCallback.h>
#include <concepts>

namespace ros2::robot {

class RobotInterface
{
public:

	RobotInterface(){};
	virtual ~RobotInterface(){};

	virtual double getJoint(int i)  const = 0;

	virtual std::vector<double> getJoints()  const = 0;

	virtual Rigid getEEF( ) const = 0;

	virtual bool setJoint(int i, double val) = 0;

	virtual bool setJoints(const std::vector<double>&) = 0;

	virtual unsigned size() const = 0 ;

	virtual Rigid directModel(const std::vector<double> & q) const  = 0;

	virtual Rigid getLinkTransformation(unsigned i, double q) const = 0;
};


template<typename T>
concept C_MODEL = requires(T /* x */)
{
	//This is a concept. It sets requirements for the MODEL template that is used in the next class (TRobotInterface)

	//This first requirement states that the class should implement a static method called size() that should strictly return
	//an unsigned
	{T::size()} 				-> std::same_as<unsigned>;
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

template<C_MODEL MODEL>
class TRobotInterface : public RobotInterface {
public:

    typedef flow::Vec<MODEL::size(),double> Joint;
    typedef flow::Vec<MODEL::size(),bool> bJoint;


	virtual double getJoint(int i) const override {return m_configuration[i];};

	virtual std::vector<double> getJoints()  const override { return std::vector<double>(m_configuration.begin(),m_configuration.end()); }

	virtual Rigid getEEF( ) const override  { return directModel(getJoints()); }

	virtual bool setJoint(int i, double val) override
	{
		if(i>=MODEL::size()) return false;

		m_configuration[i] = val;
		return true;

	};

	virtual bool setJoints(const std::vector<double>& in) override
	{
		if(in.size()!=MODEL::size()) return false;

		for(unsigned i=0; i< MODEL::size(); ++i)
		{
			m_configuration[i] = in[i];
		}
		return true;
	}

	virtual unsigned size() const override { return MODEL::size(); } ;


	virtual Rigid directModel(const std::vector<double> & q) const override
	{
        Rigid T = Rigid(Vector3(0,0,0), Quat(0,0,0,1));
        for (unsigned i = 0; i < MODEL::size(); i++) {
            T *= getLinkTransformation(i,q[i]);
        }

        return T;
    }

	virtual Rigid getLinkTransformation(unsigned i, double q) const override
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

      if (! MODEL::isModified()) { //// THIS IS THE NORMAL VERSION OF DH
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
      } else { //// THIS IS THE MODIFIED VERSION OF DH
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

	//  bool iterativeInverseModel(const Vector3 & targetPosition, const Quat & targetOrientation, Joint &q) {
//
//      Quat invTargetOrientation = targetOrientation.inverse();
//
//      double tr_error,rotError;
//      unsigned it = 0;
//      while (it < d_maxIt.getValue()) {
//          for (unsigned i = 0; i < MODEL::size(); ++i) {
//              if (q[i]<MODEL::getMinValues(i)) q[i]=MODEL::getMinValues(i);
//              else if (q[i]>MODEL::getMaxValues(i)) q[i]=MODEL::getMaxValues(i);
//          }
//
//
//          Rigid eeRigid = directModel(q);
//          Vector3 eePosition = eeRigid.getCenter();
//          Quat eeOrientation = eeRigid.getOrientation();
//
//          // Error calculations:
//          Vector3 trError = targetPosition - eePosition;
//          tr_error = trError.norm();
//          Quat rot_error = eeOrientation * invTargetOrientation;
//
////          std::cout << "OK R TranslationError = " << tr_error << "   rot Error = " << rotError << std::endl;
////          std::cout << "Target Quat = " << targetOrientation << "   Robot Quat = " << eeOrientation << std::endl;
////          std::cout << "QuatErr = " << rot_error << std::endl;
//
//          rotError = computeRotationError(rot_error);
//
//          if (tr_error < d_translationError.getValue() && rotError < d_rotationError.getValue()) {
//              std::cout << std::setprecision(4) << "converged q final:" << q << std::endl;
//              return true;
//          }
//
//          // Jacobian Computation:
//          Eigen::MatrixXd J    = jacobian(q, eePosition, eeOrientation);
//          Eigen::MatrixXd invJ = pinv(J);
//
//          // Problem Resolution
//          Eigen::VectorXd Fx  = eigenVector(trError, rot_error);
//          Eigen::VectorXd mdq = invJ * Fx;  // mdq = -dq
//
//          int disp = 0;
//          for (unsigned i = 0; i < MODEL::size(); ++i) {
//              if (d_targetDof.getValue()[i]) {
//                  q[i] -= mdq(disp++);
//              }
//          }
//          it++;
//      }
//
//      // q = old_q;
//      sout << "No convergence after " << it << " of iterations of inverse model, TranslationError = " << tr_error << "   rot Error = " << rotError << sendl;
//      return false;
//  }
//
//
//private:
//
//  /**
//   * Finite differences Jacobian computation
//   * @return Jacobian Matrix dx/dq
//   */
//  inline Eigen::MatrixXd jacobian(const Joint & q, const Vector3 & eePosition, const Quat & eeOrientation) {
//      int JLin = 0, JCol = 0;
//
//      for (unsigned i = 0; i < MODEL::size(); ++i) {
//          if (d_targetDof.getValue()[i]) ++JLin;
//          if (d_jointDof.getValue()[i]) ++JCol;
//      }
//      Eigen::MatrixXd J(JLin, JCol);
//
//      // End Effector
//      Joint q2;
//      for (unsigned i = 0; i < MODEL::size(); i++) q2[i] = q[i];
//
////      double dx = 0.001;
////      this->get_parameter("dx", dx);
//
//      Quat invTargetOrientation = eeOrientation.inverse();
//
//      // Loop to implement next column of J
//      int j0 = 0;
//      for (unsigned j = 0; j < MODEL::size(); ++j) {
//          if (! d_jointDof.getValue()[j]) continue;
//          q2[j] += d_dx.getValue()[j];
//          Rigid eeRigid = directModel(q2);
//          Vector3 ee_pos  = eeRigid.getCenter();
//          Quat ee_Quat = eeRigid.getOrientation();
//
//          Vector3 trans_error = eePosition - ee_pos;
//          Quat rot_error = ee_Quat * invTargetOrientation;
//
//          Eigen::VectorXd jline = eigenVector(trans_error, rot_error);
//
//          for (int i = 0; i < JLin; ++i) {
//              J(i, j0) = jline(i) / d_dx.getValue()[j];
//          }
//
//          q2[j] = q[j];
//          ++j0;
//      }
//
//      return J;
//  }
//
  inline double computeTranslationError(const Vector3 & v, const Vec6b & targetCartesianDof) {
      double t = 0.0;
      if (targetCartesianDof[0]) t += v[0] * v[0];
      if (targetCartesianDof[1]) t += v[1] * v[1];
      if (targetCartesianDof[2]) t += v[2] * v[2];
      return t;
  }

  inline double computeRotationError(const Quat & R, const Vec6b & targetCartesianDof) {
      Vector3 euler = R.toEulerVector();

      double error = 0.0;
      if (targetCartesianDof[3]) error += fabs(euler[0]);
      if (targetCartesianDof[4]) error += fabs(euler[1]);
      if (targetCartesianDof[5]) error += fabs(euler[2]);

      return error;
  }

  inline Eigen::VectorXd eigenVector(const Vector3 & T, const Quat & R, const Vec6b & targetCartesianDof) {
      int JLin = 0;
      for (unsigned i = 0; i < MODEL::size(); ++i) {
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

  inline Eigen::MatrixXd pinv(const Eigen::MatrixXd& J) {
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

	Joint m_configuration;
};

}
