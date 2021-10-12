#pragma once

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <Rigid.h>
#include <RobotModel.h>

namespace robot {

class RobotInterface {
public:
  typedef Eigen::VectorXd Joint;
  typedef std::vector<bool> TargetDof;
  typedef std::vector<bool> JointDof;

  static inline Rigid directModel(const Model * M,const Joint & q) {
      Rigid T = Rigid(Eigen::Vector3d(0,0,0), Eigen::Quaterniond(1,0,0,0));
      for (unsigned i = 0; i < q.size(); i++) T *= RobotInterface::getLinkTransformation(M->getTheta(i),
                                                                                         M->getAlpha(i),
                                                                                         M->getOffset(i),
                                                                                         M->getLength(i),
                                                                                         q[i]);
      return T;
  }


  static inline Eigen::Matrix4d compute_dh_Matrix(double teta,double alpha, double a, double d) {
      Eigen::Matrix4d M;

      const double dh_ct = cos(teta);
      const double dh_st = sin(teta);
      const double dh_ca = cos(alpha);
      const double dh_sa = sin(alpha);
      const double dh_a = a;
      const double dh_d = d;

      M(0,0) = dh_ct;
      M(0,1) = -dh_st*dh_ca;
      M(0,2) = dh_st*dh_sa;
      M(0,3) = dh_a*dh_ct;

      M(1,0) = dh_st;
      M(1,1) = dh_ct*dh_ca;
      M(1,2) = -dh_ct*dh_sa;
      M(1,3) = dh_a*dh_st;

      M(2,0) = 0;
      M(2,1) = dh_sa;
      M(2,2) = dh_ca;
      M(2,3) = dh_d;

      M(3,0) = 0;
      M(3,1) = 0;
      M(3,2) = 0;
      M(3,3) = 1;

      return M;
  }

  static inline Rigid getLinkTransformation(double theta, double alpha, double offset, double length, double q) {
      Eigen::Matrix4d DH = compute_dh_Matrix(theta,alpha,offset,length);

      const double ct = cos(q);
      const double st = sin(q);

      Eigen::Matrix3d M;

      M(0,0) =  DH(0,0)*ct + DH(0,1)*st;
      M(0,1) = -DH(0,0)*st + DH(0,1)*ct;
      M(0,2) =  DH(0,2);

      M(1,0) =  DH(1,0)*ct + DH(1,1)*st;
      M(1,1) = -DH(1,0)*st + DH(1,1)*ct;
      M(1,2) =  DH(1,2);

      M(2,0) =  DH(2,0)*ct + DH(2,1)*st;
      M(2,1) = -DH(2,0)*st + DH(2,1)*ct;
      M(2,2) =  DH(2,2);


//      M1[0][3] =  M[0][3];
//      M1[1][3] =  M[1][3];
//      M1[2][3] =  M[2][3];

      Eigen::Vector3d position;
//      position[0] =  DH(3,0)*ct + DH(3,1)*st;
//      position[1] = -DH(3,0)*st + DH(3,1)*ct;
//      position[2] =  DH(3,2);

      position[0] =  DH(0,3);
      position[1] =  DH(1,3);
      position[2] =  DH(2,3);


//      std::cout << DH << std::endl << std::endl;


//      M1[3][3] =  M[3][3];


//      double ct = cos(q + theta);
//      double st = sin(q + theta);
//      double ca = cos(alpha);
//      double sa = sin(alpha);
//      double a  = length;
//      double d  = offset;

//      Eigen::Matrix3d M;
//      M(0,0) = ct;
//      M(0,1) = -st * ca;
//      M(0,2) = st * sa;

//      M(1,0) = st;
//      M(1,1) = ct * ca;
//      M(1,2) = -ct * sa;

//      M(2,0) = 0;
//      M(2,1) = sa;
//      M(2,2) = ca;

//      Eigen::Vector3d position;
//      position[0] = a * ct;
//      position[1] = a * st;
//      position[2] = d;

      Eigen::Quaterniond orientation(M);

      return Rigid(position,orientation);
  }



  static inline Joint iterativeInverseModel(unsigned maxIt,double translationError,double rotationError,double dx,
                              const Eigen::Vector3d& targetPosition, const Eigen::Quaterniond& targetOrientation,
                              const Model * M, Joint q,
                              const TargetDof & targetDof, const JointDof & jointDof) {
      unsigned it     = 0;
      double tr_error = 0.0;
      double rotError = 0.0;

      Eigen::Quaterniond invTargetOrientation = targetOrientation.inverse();

//      unsigned maxIt = 100;
//      this->get_parameter("maxIteration", maxIt);

//      double translationError = 0.001;
//      this->get_parameter("epsilon", translationError);

//      double rotationError = 0.0001;
//      this->get_parameter("rotationError", rotationError);

      while (it < maxIt) {
          Rigid eeRigid = directModel(M,q);
          Eigen::Vector3d eePosition = eeRigid.center;
          Eigen::Quaterniond eeOrientation = eeRigid.orientation;

          // Error calculations:
          Eigen::Vector3d trError = targetPosition - eePosition;
          tr_error      = trError.norm();
          // tr_error= computeTranslationError(trError, targetDof);
          Eigen::Quaterniond rot_error = eeOrientation * invTargetOrientation;
          rotError       = computeRotationError(rot_error, targetDof);

          if (tr_error < translationError && rotError < rotationError) return q;

          // Jacobian Computation:
          Eigen::MatrixXd J    = jacobian(dx, M, q, eePosition, eeOrientation, targetDof, jointDof);
          Eigen::MatrixXd invJ = pinv(J);

          // Problem Resolution
          Eigen::VectorXd Fx  = eigenVector(trError, rot_error, targetDof);
          Eigen::VectorXd mdq = invJ * Fx;  // mdq = -dq

          int disp = 0;
          for (int i = 0; i < q.size(); ++i) {
              if (jointDof[i]) {
                  q[i] -= mdq(disp++);
              }
          }
          it++;
      }
      // q = old_q;
      std::cerr << "No convergence after " << it << " of iterations of inverse model, TranslationError = " << tr_error << "   rot Error = " << rotError << std::endl;

      return q;
  }


private:

  /**
   * Finite differences Jacobian computation
   * @return Jacobian Matrix dx/dq
   */
  static inline Eigen::MatrixXd jacobian(double dx, const Model * M, const Joint & q, const Eigen::Vector3d& eePosition, const Eigen::Quaterniond & eeOrientation, const TargetDof & targetDof, const JointDof & jointDof) {
      int JLin = 0, JCol = 0;

      for (int i = 0; i < q.size(); ++i) {
          if (targetDof[i]) ++JLin;
          if (jointDof[i]) ++JCol;
      }
      Eigen::MatrixXd J(JLin, JCol);

      // End Effector
      Joint q2;
      q2.resize(q.size());
      for (int i = 0; i < q.size(); i++) q2[i] = q[i];

//      double dx = 0.001;
//      this->get_parameter("dx", dx);

      // Loop to implement next column of J
      int j0 = 0;
      for (int j = 0; j < q.size(); ++j) {
          if (jointDof[j]) {
              q2[j] += dx;
              Rigid eeRigid = directModel(M,q2);
              Eigen::Vector3d ee_pos  = eeRigid.center;
              Eigen::Quaterniond ee_Quat = eeRigid.orientation;

              Eigen::Vector3d trans_error = eePosition - ee_pos;
              Eigen::Quaterniond rot_error = ee_Quat * eeOrientation.inverse();

              Eigen::VectorXd jline = eigenVector(trans_error, rot_error, targetDof);

              for (int i = 0; i < JLin; ++i) {
                  J(i, j0) = jline(i) / dx;
              }

              q2[j] = q[j];
              ++j0;
          }
      }
      return J;
  }

  static inline double computeTranslationError(const Eigen::Vector3d& v, const TargetDof & targetDof) {
      double t = 0.0;
      if (targetDof[0]) t += v[0] * v[0];
      if (targetDof[1]) t += v[1] * v[1];
      if (targetDof[2]) t += v[2] * v[2];
      return t;
  }

  static inline double computeRotationError(const Eigen::Quaterniond& R, const TargetDof & targetDof) {
      Eigen::Vector3d euler = toEulerVector(R);

      double d0 = (targetDof[3]) ? cos(euler[0]) : 1.0;
      double d1 = (targetDof[4]) ? cos(euler[1]) : 1.0;
      double d2 = (targetDof[5]) ? cos(euler[2]) : 1.0;

      double a = 0.5 * (d0 + d1 + d2 - 1);

      if (a > 1.0)
          a = 1.0;
      else if (a < -1.0)
          a = -1.0;

      return acos(a);
  }

  static inline Eigen::VectorXd eigenVector(const Eigen::Vector3d& T, const Eigen::Quaterniond & R, const TargetDof & targetDof) {
      int JLin = 0;
      for (unsigned i = 0; i < targetDof.size(); ++i) {
          if (targetDof[i]) JLin++;
      }

      Eigen::VectorXd Fx(JLin);

      int i0 = 0;
      if (targetDof[0]) Fx(i0++) = T[0];
      if (targetDof[1]) Fx(i0++) = T[1];
      if (targetDof[2]) Fx(i0++) = T[2];

      Eigen::Vector3d euler = toEulerVector(R);

      if (targetDof[3]) Fx(i0++) = euler[0];
      if (targetDof[4]) Fx(i0++) = euler[1];
      if (targetDof[5]) Fx(i0++) = euler[2];

      return Fx;
  }

  static inline Eigen::Vector3d toEulerVector(const Eigen::Quaterniond & Q) {
      Eigen::Quaterniond q = Q;
      q.normalize();

      // Cancel numerical drifting by clamping on [-1 ; 1]
      double y = std::max(double(-1.0), std::min(double(1.0), double(2.)*(q.w()*q.y() - q.z()*q.x())));

      Eigen::Vector3d vEuler;
      vEuler[0] = atan2(2*(q.w()*q.x() + q.y()*q.z()) , (1-2*(q.x()*q.x() + q.y()*q.y())));   //roll
      vEuler[1] = asin(y); // pitch
      vEuler[2] = atan2(2*(q.w()*q.z() + q.x()*q.y()) , (1-2*(q.y()*q.y() + q.z()*q.z())));   //yaw
      return vEuler;
  }

  static inline Eigen::MatrixXd pinv(const Eigen::MatrixXd& J) {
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


private:
    rclcpp::TimerBase::SharedPtr m_update_timer;

};

}
