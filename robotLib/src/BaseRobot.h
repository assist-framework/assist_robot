#pragma once

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <Eigen/SVD>
#include <Gui.h>
#include <BaseMesh.h>
#include <string>
#include <iostream>
#include <filesystem>
#include <set>
#include <Rigid.h>
#include <map>
#include <Data.h>

namespace robot {

class BaseRobot {
private:
  std::map<std::string,BaseData *> m_data;

public:
  friend class BaseData;

  static std::shared_ptr<BaseRobot> create(std::string filename);

  Data<unsigned> d_njoints;
  Data<unsigned> d_maxIt;
  Data<double> d_translationError;
  Data<double> d_rotationError;
  Data<double> d_dx;
  Data<std::vector<double> > d_theta;
  Data<std::vector<double> > d_offset;
  Data<std::vector<double> > d_length;
  Data<std::vector<double> > d_alpha;
  Data<std::vector<double> > d_minValues;
  Data<std::vector<double> > d_maxValues;
  Data<DrawBBox> d_bbox;
  Data<std::string> d_obj;

  BaseRobot()
  : d_njoints(this,"njoints",0)
  , d_maxIt(this,"maxIt",100)
  , d_translationError(this,"translationError",0.001)
  , d_rotationError(this,"rotationError",0.0001)
  , d_dx(this,"dx",0.001)
  , d_theta(this,"theta")
  , d_offset(this,"offset")
  , d_length(this,"length")
  , d_alpha(this,"alpha")
  , d_minValues(this,"minValues")
  , d_maxValues(this,"maxValues")
  , d_bbox(this,"bbox")
  , d_obj(this,"obj"){}

  DrawBBox getDrawBBox() {
    return d_bbox.getValue();
  }

  void draw();

  void setJoint(const Eigen::VectorXd & joint) {
      m_actualJoints = joint;
  }

  Rigid directModel(Eigen::VectorXd q) {
      Rigid T = Rigid(Eigen::Vector3d(), Eigen::Quaterniond());
      for (int i = 0; i < q.size(); i++) T *= getLinkTransformation(i, q[i]);
      return T;
  }

  Rigid getLinkTransformation(int index, double q) {
      double ct = cos((q + d_theta.getValue()[index]));
      double st = sin((q + d_theta.getValue()[index]));
      double ca = cos(d_alpha.getValue()[index]);
      double sa = sin(d_alpha.getValue()[index]);
      double d  = d_offset.getValue()[index];
      double a  = d_length.getValue()[index];

      Eigen::Matrix3d M;
      M(0,0) = ct;
      M(0,1) = -st * ca;
      M(0,2) = st * sa;

      M(1,0) = st;
      M(1,1) = ct * ca;
      M(1,2) = -ct * sa;

      M(2,0) = 0;
      M(2,1) = sa;
      M(2,2) = ca;

      Eigen::Vector3d position;
      position[0] = a * ct;
      position[1] = a * st;
      position[2] = d;

      return Rigid(position,Eigen::Quaterniond(M));
  }


  Eigen::VectorXd inverseModel(const Eigen::Vector3d & targetPosition, const Eigen::Quaterniond & targetOrientation) {
      Eigen::VectorXd jointAngles = m_actualJoints;
      std::vector<bool> targetDof;
      std::vector<bool> totalDof;

      targetDof.resize(jointAngles.size(),true);
      totalDof.resize(jointAngles.size(),true);

      jointAngles                 = iterativeInverseModel(targetPosition, targetOrientation, jointAngles,targetDof, totalDof);
      jointAngles                 = wrapAngles(jointAngles);
      return jointAngles;
  }

  Eigen::VectorXd wrapAngles(const Eigen::VectorXd& angles) {
      Eigen::VectorXd wrappedAngles = angles;
      // Unwrap resulting angles
      for (unsigned i = 0; i < angles.size(); i++) {
          if (wrappedAngles[i] > 0)
              wrappedAngles[i] = fmod(wrappedAngles[i], 2 * M_PI);
          else
              wrappedAngles[i] = -fmod(-wrappedAngles[i], 2 * M_PI);
          if (wrappedAngles[i] > M_PI)
              wrappedAngles[i] -= 2 * M_PI;
          else if (wrappedAngles[i] < -M_PI) {
              wrappedAngles[i] += 2 * M_PI;
          }
      }
      return wrappedAngles;
  }

  Eigen::VectorXd iterativeInverseModel(const Eigen::Vector3d& targetPosition, const Eigen::Quaterniond& targetOrientation, Eigen::VectorXd q, const std::vector<bool> & targetDof, const std::vector<bool> & totalDof) {
      unsigned it     = 0;
      double tr_error = 0.0;
      double rotError = 0.0;

      Eigen::Vector3d eePosition;
      Eigen::Quaterniond eeOrientation;
      Eigen::Quaterniond invTargetOrientation = targetOrientation.inverse();

      while (it < d_maxIt.getValue()) {
          Rigid eeRigid = directModel(q);
          eePosition    = eeRigid.center;
          eeOrientation = eeRigid.orientation;

          // Error calculations:
          Eigen::Vector3d trError = targetPosition - eePosition;
          tr_error      = trError.norm();
          // tr_error= computeTranslationError(trError, targetDof);
          Eigen::Quaterniond rot_error = eeOrientation * invTargetOrientation;
          rotError       = computeRotationError(rot_error, targetDof);

          if (tr_error < d_translationError.getValue() && rotError < d_rotationError.getValue()) {
              return q;
          }
          // Jacobian Computation:
          Eigen::MatrixXd J    = jacobian(q, eePosition, eeOrientation, targetDof, totalDof);
          Eigen::MatrixXd invJ = pinv(J);

          // Problem Resolution
          Eigen::VectorXd Fx  = eigenVector(trError, rot_error, targetDof);
          Eigen::VectorXd mdq = invJ * Fx;  // mdq = -dq

          int disp = 0;
          for (int i = 0; i < q.size(); ++i) {
              if (totalDof[i]) {
                  q[i] -= mdq(disp++);
              }
          }
          it++;
      }
      // q = old_q;
      std::cerr << "No convergence after " << it << " of iterations of inverse model, TranslationError = " << tr_error << "   rot Error = " << rotError << std::endl;

      return q;
  }

  /**
   * Finite differences Jacobian computation
   * @return Jacobian Matrix dx/dq
   */
  Eigen::MatrixXd jacobian(const Eigen::VectorXd& q, const Eigen::Vector3d& eePosition, const Eigen::Quaterniond & eeOrientation, const std::vector<bool>& targetDof, const std::vector<bool>& totalDof) {
      int JLin = 0, JCol = 0;

      for (int i = 0; i < q.size(); ++i) {
          if (targetDof[i]) ++JLin;
          if (totalDof[i]) ++JCol;
      }
      Eigen::MatrixXd J(JLin, JCol);

      // End Effector
      Eigen::Vector3d ee_pos = eePosition;
      Eigen::Quaterniond ee_Quat = eeOrientation;
      Eigen::VectorXd q2;
      q2.resize(q.size());
      for (int i = 0; i < 6; i++) q2[i] = q[i];

      // Loop to implement next column of J
      int j0 = 0;
      for (int j = 0; j < q.size(); ++j) {
          if (totalDof[j]) {
              q2[j] += d_dx.getValue();
              Rigid eeRigid = directModel(q2);
              ee_pos  = eeRigid.center;
              ee_Quat = eeRigid.orientation;

              Eigen::Vector3d trans_error = eePosition - ee_pos;
              // Eigen::Quaterniond rot_error = (eeOrientation.inverse()) * ee_Quat; //old version
              Eigen::Quaterniond rot_error = ee_Quat * eeOrientation.inverse();

              Eigen::VectorXd jline = eigenVector(trans_error, rot_error, targetDof);

              for (int i = 0; i < JLin; ++i) {
                  J(i, j0) = jline(i) / d_dx.getValue();
              }

              q2[j] = q[j];
              ++j0;
          }
      }
      return J;
  }

  double computeTranslationError(const Eigen::Vector3d& v, const std::vector<bool>& targetDof) {
      double t = 0.0;
      if (targetDof[0]) t += v[0] * v[0];
      if (targetDof[1]) t += v[1] * v[1];
      if (targetDof[2]) t += v[2] * v[2];
      return t;
  }

  double computeRotationError(const Eigen::Quaterniond& R, const std::vector<bool>& targetDof) {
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

  Eigen::VectorXd eigenVector(const Eigen::Vector3d& T, const Eigen::Quaterniond & R, const std::vector<bool>& targetDof) {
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

  Eigen::Vector3d toEulerVector(const Eigen::Quaterniond & Q) {
      Eigen::Quaterniond q = Q;
      q.normalize();

      // Cancel numerical drifting by clamping on [-1 ; 1]
      double y = std::max(double(-1.0), std::min(double(1.0), double(2.)*(q.w()*q.y() - q.z()*q.x())));

      Eigen::Vector3d vEuler;
      vEuler[0] = atan2(2*(q.w()*q.x() + q.y()*q.z()) , (1-2*(q.x()*q.x() + q.y()*q.y())));   //roll
      vEuler[1] = asin(y); // pitch
      vEuler[2] = atan2(2*(q.z()*q.z() + q.x()*q.y()) , (1-2*(q.y()*q.y() + q.z()*q.z())));   //yaw
      return vEuler;
  }

  Eigen::MatrixXd pinv(const Eigen::MatrixXd& J) {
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

  void addData(std::string name,BaseData * d) {
      m_data[name] = d;
  }

protected:
  std::vector<std::shared_ptr<BaseMesh> > m_meshes;
  Eigen::VectorXd m_actualJoints;
};

}
