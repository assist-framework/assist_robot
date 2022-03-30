#pragma once

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <sofa/core/objectmodel/BaseObject.h>
#include <sofa/type/RigidTypes.h>
#include <GL/gl.h>
#include <sofa/core/objectmodel/DataCallback.h>

namespace ros2::robot {

template<class MODEL>
class InverseRobot : public sofa::core::objectmodel::BaseObject {
public:
    typedef sofa::type::Vec<MODEL::size(),double> Joint;
    typedef sofa::type::Vec<6,bool> TargetDof;
    typedef sofa::type::Vec<MODEL::size(),bool> JointDof;

    typedef sofa::type::Vector3 Vector3;
    typedef sofa::type::Rigid3dTypes Rigid;
    typedef sofa::type::Quatd Quat;
    typedef sofa::type::Mat3x3d Matrix3d;

    sofa::Data<unsigned> d_maxIt;
    sofa::Data<double> d_translationError;
    sofa::Data<double> d_rotationError;
    sofa::Data<Joint> d_dx;

    sofa::Data<sofa::type::Vec<6,bool> > d_targetDof;
    sofa::Data<sofa::type::Vec<MODEL::size(),bool> > d_jointDof;

    sofa::Data<Joint> d_inJoints;
    sofa::Data<Rigid> d_inPosition;
    sofa::Data<Joint> d_outJoints;

    sofa::core::objectmodel::DataCallback c_joint;

    InverseRobot()
    : d_maxIt(initData(&d_maxIt, (unsigned) 100, "maxIteration", "max Iteration for inverse model"))
    , d_translationError(initData(&d_translationError, 0.001, "translationError", "Translation error for inverse model"))
    , d_rotationError(initData(&d_rotationError, 0.0001, "rotationError", "Rotation error for inverse model"))
    , d_dx(initData(&d_dx, Joint(0.001), "dx", "Dx used to build the Jacobian"))
    , d_targetDof(initData(&d_targetDof, sofa::type::Vec<6,bool>(true), "targetDof", "Target Dofs"))
    , d_jointDof(initData(&d_jointDof, sofa::type::Vec<MODEL::size(),bool>(true), "jointDof", "Target Dofs"))
    , d_inJoints(initData(&d_inJoints, Joint(), "inJoint", "Joint input (used ad initialization)"))
    , d_inPosition(initData(&d_inPosition, Rigid(), "inPos", "Joint Dofs"))
    , d_outJoints(initData(&d_outJoints, Joint(), "outJoint", "Joint Dofs"))
    {
        c_joint.addInput(&d_inPosition);
        c_joint.addCallback(std::bind(&InverseRobot::updateJoints,this));
    }

    void updateJoints() {
        Rigid inPos = d_inPosition.getValue();

        Joint & outJoint = *d_outJoints.beginEdit();
        outJoint = d_inJoints.getValue();
        iterativeInverseModel(inPos.getCenter(),inPos.getOrientation(),outJoint);
//        InverseKinematicsModel(inPos.getCenter(),inPos.getOrientation(),outJoint);
        d_outJoints.endEdit();
    }

    inline Rigid directModel(const Joint & q) {
        Rigid T = Rigid(Vector3(0,0,0), Quat(0,0,0,1));
        for (unsigned i = 0; i < MODEL::size(); i++) {
            T *= getLinkTransformation(i,q[i]);
        }

        return T;
    }

    inline Rigid getLinkTransformation(unsigned i, double q) {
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

      Matrix3d M;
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

      ///THE FOLLOWING IS EQUIVALENT TO THE PREVIOUS ONE BUT MORE EFFICIENT ==> IT SHOULD BE THE FINAL CODE

//      double dhm_ct = cos(q + theta);
//      double dhm_st = sin(q + theta);

//      M(0,0) = dhm_ct;
//      M(0,1) = -dhm_st * dh_ca;
//      M(0,2) = dhm_st * dh_sa;

//      M(1,0) = dhm_st;
//      M(1,1) = dhm_ct * dh_ca;
//      M(1,2) = -dhm_ct * dh_sa;

//      M(2,0) = 0;
//      M(2,1) = dh_sa;
//      M(2,2) = dh_ca;

//      position[0] = dh_d * dhm_ct;
//      position[1] = dh_d * dhm_st;
//      position[2] = dh_a;

//      for (unsigned j=0;j<3;j++) {
//          for (unsigned i=0;i<3;i++)
//              std::cout << M(j,i) << " ";
//          std::cout << std::endl;
//      }

//      std::cout << std::endl;
//      std::cout << std::endl;

      Quat orientation;
      orientation.fromMatrix(M);

      return Rigid(position,orientation);
  }

//    bool InverseKinematicsModel(const Vector3 & targetPosition, const Quat & targetOrientation, Joint & q) {

//        bool bDebug = true;
//        if (MODEL::size() < 6)
//            return false;
//        else{

//             Joint j = q;

//             static const double d[6] = { 0.3, 0.0 ,   0.0, 0.16, 0.0, 0.072 };
//             static const double a[6] = { 0.0, 0.25, -0.09, 0.0 , 0.0, 0.0 };
////             static const double d[6] ={ 300.0, 0.0, 0.0, 160.0, 0.0, 72.0 };
////             static const double a[6] = { 0.0, 250.0, -90.0, 0.0, 0.0, 0.0 };
////             static const double alpha[6] = { -M_PI/2, 0.0, M_PI/2, -M_PI/2, M_PI/2, 0.0 };


////             double S1 = sin(j[0]), S2 = sin(j[1]), S3 = sin(j[2]), S4 = sin(j[3]), S5 = sin(j[4]), S6 = sin(j[5]);
////             double C1 = cos(j[0]), C2 = cos(j[1]), C3 = cos(j[2]), C4 = cos(j[3]), C5 = cos(j[4]), C6 = cos(j[5]);

////             double nx =-S6*(C4*S1+S4*(C1*C2*C3-C1*S2*S3))
////                        -C6*(C5*(S1*S4-C4*(C1*C2*C3-C1*S2*S3))+S5*(C1*C2*S3+C1*C3*S2));
////             double ny = S6*(C1*C4+S4*(S1*S2*S3-C2*C3*S1))
////                        +C6*(C5*(C1*S4-C4*(S1*S2*S3-C2*C3*S1))-S5*(C2*S1*S3+C3*S1*S2));
////             double nz = C6*(S5*(C2*C3-S2*S3)+C4*C5*(C2*S3+C3*S2))-S4*S6*(C2*S3+C3*S2);


////             double ox = S6*(C5*(S1*S4-C4*(C1*C2*C3-C1*S2*S3))+S5*(C1*C2*S3+C1*C3*S2))
////                        -C6*(C4*S1+S4*(C1*C2*C3-C1*S2*S3));
////             double oy =-S6*(C5*(C1*C4-C4*(S1*S2*S3-C2*C3*S1))-S5*(C2*S1*S3+C3*S1*S2))
////                        +C6*(C4*C1+S4*(S1*S2*S3-C1*C2*C3));
////             double oz =-S6*(S5*(C2*C3-S2*S3)+C4*C5*(C2*S3+C3*S2))-S4*C6*(C2*S3+C3*S2);

////             double ax = S5*(S1*S4-C4*(C1*C2*C3-C1*S2*S3))-C5*(C1*C2*S3+C1*C3*S2);
////             double ay =-S5*(C1*S4-C4*(S1*S2*S3-C2*C3*S1))-C5*(C2*S1*S3+C3*S1*S2);
////             double az = C5*(C2*C3-S2*S3)-C4*S5*(C2*S3+C3*S2);
////             double Px = d[5]*(S5*(S1*S4-C4*(C1*C2*C3-C1*S2*S3))-C5*(C1*C2*S3+C1*C3*S2))
////                        -d[3]*(C1*C2*S3+C1*C3*S2)+a[1]*C1*C2+a[2]*C1*C2*C3-a[3]*C1*S2*S3;
////             double Py = a[1]*C2*S1
////                         -d[5]*(S5*(C1*S4-C4*(S1*S2*S3-C2*C3*S1))+C5*(S1*C2*S3+S1*C3*S2))
////                         -d[3]*(S1*C2*S3+S1*S2*C3)+a[2]*S1*C2*C3-a[2]*S1*S2*S3;
////             double Pz = d[0]+d[3]*(C2*C3-S2*S3)+d[5]*(C5*(C2*C3-S2*S3)-C4*S5*(C2*S3+C3*S2))
////                        +a[1]*S2+a[2]*C2*S3+a[2]*C3*S2;

////             double A = C1*(Px-ax*d[5])+S1*(Py-ay*d[6]);
////             double B = Pz-d[0]-d[6]*az;
//             double X = 2*a[1]*a[2];
//             double Y = 2*a[1]*d[3];
////             double Z = A*A+B*B-a[1]*a[1]-a[2]*a[2]-d[3]*d[3];
//             double Z =  X*(C2*(C2*C3-S2*S3)+S2*(S2*C3+C2*S3))+Y*(S2*(C2*C3-S2*S3)+C2*(S2*C3+C2*S3));
//             double R = sqrt(X*X+Y*Y);
//             double omega = atan(Y/X);
//             double K1 = C1*(Px-ax*d[5])+S1*(Py-ay*d[5]);
//             double K2 = d[0]-Pz+az*d[5];
//             double D  = a[2]*C3-d[3]*S3+a[1];
//             double S = sqrt(K1*K1+K2*K2);
//             double gamma = atan(-K2/K1);

//             double S23 = S2*C3+S3*C2;
//             double C23 = C2*C3-S2*S3;

//             if (bDebug)
//             {
////                std::cout << "Sin:" << S1 << " " << S2 << " " << S3 << " " << S4 << " " << S5 << " " << S6 << std::endl;
////                std::cout << "Cos:" << C1 << " " << C2 << " " << C3 << " " << C4 << " " << C5 << " " << C6 << std::endl;
////                std::cout << "n  :" << nx << " " << ny << " " << nz << std::endl;
////                std::cout << "o  :" << ox << " " << oy << " " << oz << std::endl;
////                std::cout << "a  :" << ax << " " << ay << " " << az << std::endl;
////                std::cout << "P  :" << Px << " " << Py << " " << Pz << std::endl;
////                std::cout << "X  :" << X << ".  Y:" << Y << std::endl;
////                std::cout << "Z  :" << Z << ".  R:" << R << ".  Omega:" << omega << std::endl;
//             }
//             q[0] = atan2((Py-ay*d[5]),(Px-ax*d[5]));
//             q[1] = gamma+ acos(D/S);
//             q[2] = acos(Z/R) - omega;
//             q[3] = atan2((ay*C1-ax*S1),(az*S23+ax*C23*C1+ay*C23*S1));
//             q[4] = acos(az*C23-ax*S23*C1-ay*S23*S1);
//             q[5] = atan2(-(oz*C23-ox*S23*C1-oy*S23*S1),(nz*C23-nx*S23*C1-ny*S23*S1));

//             std::cout << "q:" << q << std::endl;
//            return true;
//        }
//  }

  bool iterativeInverseModel(const Vector3 & targetPosition, const Quat & targetOrientation, Joint & q) {

      Quat invTargetOrientation = targetOrientation.inverse();

      double tr_error,rotError;
      unsigned it = 0;
      while (it < d_maxIt.getValue()) {
          for (unsigned i = 0; i < MODEL::size(); ++i) {
              if (q[i]<MODEL::getMinValues(i)) q[i]=MODEL::getMinValues(i);
              else if (q[i]>MODEL::getMaxValues(i)) q[i]=MODEL::getMaxValues(i);
          }


          Rigid eeRigid = directModel(q);
          Vector3 eePosition = eeRigid.getCenter();
          Quat eeOrientation = eeRigid.getOrientation();

          // Error calculations:
          Vector3 trError = targetPosition - eePosition;
          tr_error = trError.norm();
          Quat rot_error = eeOrientation * invTargetOrientation;

//          std::cout << "OK R TranslationError = " << tr_error << "   rot Error = " << rotError << std::endl;
//          std::cout << "Target Quat = " << targetOrientation << "   Robot Quat = " << eeOrientation << std::endl;
//          std::cout << "QuatErr = " << rot_error << std::endl;

          rotError = computeRotationError(rot_error);

          if (tr_error < d_translationError.getValue() && rotError < d_rotationError.getValue()) {
              return true;
          }

          // Jacobian Computation:
          Eigen::MatrixXd J    = jacobian(q, eePosition, eeOrientation);
          Eigen::MatrixXd invJ = pinv(J);

          // Problem Resolution
          Eigen::VectorXd Fx  = eigenVector(trError, rot_error);
          Eigen::VectorXd mdq = invJ * Fx;  // mdq = -dq

          int disp = 0;
          for (unsigned i = 0; i < MODEL::size(); ++i) {
              if (d_targetDof.getValue()[i]) {
                  q[i] -= mdq(disp++);
              }
          }
          it++;
      }

      // q = old_q;
      sout << "No convergence after " << it << " of iterations of inverse model, TranslationError = " << tr_error << "   rot Error = " << rotError << sendl;
      return false;
  }


private:

  /**
   * Finite differences Jacobian computation
   * @return Jacobian Matrix dx/dq
   */
  inline Eigen::MatrixXd jacobian(const Joint & q, const Vector3 & eePosition, const Quat & eeOrientation) {
      int JLin = 0, JCol = 0;

      for (unsigned i = 0; i < MODEL::size(); ++i) {
          if (d_targetDof.getValue()[i]) ++JLin;
          if (d_jointDof.getValue()[i]) ++JCol;
      }
      Eigen::MatrixXd J(JLin, JCol);

      // End Effector
      Joint q2;
      for (unsigned i = 0; i < MODEL::size(); i++) q2[i] = q[i];

//      double dx = 0.001;
//      this->get_parameter("dx", dx);

      Quat invTargetOrientation = eeOrientation.inverse();

      // Loop to implement next column of J
      int j0 = 0;
      for (unsigned j = 0; j < MODEL::size(); ++j) {
          if (! d_jointDof.getValue()[j]) continue;
          q2[j] += d_dx.getValue()[j];
          Rigid eeRigid = directModel(q2);
          Vector3 ee_pos  = eeRigid.getCenter();
          Quat ee_Quat = eeRigid.getOrientation();

          Vector3 trans_error = eePosition - ee_pos;
          Quat rot_error = ee_Quat * invTargetOrientation;

          Eigen::VectorXd jline = eigenVector(trans_error, rot_error);

          for (int i = 0; i < JLin; ++i) {
              J(i, j0) = jline(i) / d_dx.getValue()[j];
          }

          q2[j] = q[j];
          ++j0;
      }

      return J;
  }

  inline double computeTranslationError(const Vector3 & v, const TargetDof & targetDof) {
      double t = 0.0;
      if (targetDof[0]) t += v[0] * v[0];
      if (targetDof[1]) t += v[1] * v[1];
      if (targetDof[2]) t += v[2] * v[2];
      return t;
  }

  inline double computeRotationError(const Quat & R) {
      Vector3 euler = R.toEulerVector();

//      std::cout << "ANGLE X=" << euler[0] << " ANGLE Y=" << euler[1] << " ANGLE Z=" << euler[2] << std::endl;

      double error = 0.0;
      if (d_targetDof.getValue()[3]) error += fabs(euler[0]);
      if (d_targetDof.getValue()[4]) error += fabs(euler[1]);
      if (d_targetDof.getValue()[5]) error += fabs(euler[2]);

      return error;
//      double d0 = (d_targetDof.getValue()[3]) ? cos(euler[0]) : 1.0;
//      double d1 = (d_targetDof.getValue()[4]) ? cos(euler[1]) : 1.0;
//      double d2 = (d_targetDof.getValue()[5]) ? cos(euler[2]) : 1.0;

//      double a = 0.5 * (d0 + d1 + d2 - 1);

//      if (a > 1.0) a = 1.0;
//      else if (a < -1.0) a = -1.0;

//      return acos(a);
  }

  inline Eigen::VectorXd eigenVector(const Vector3 & T, const Quat & R) {
      int JLin = 0;
      for (unsigned i = 0; i < MODEL::size(); ++i) {
          if (d_targetDof.getValue()[i]) JLin++;
      }

      Eigen::VectorXd Fx(JLin);

      int i0 = 0;
      if (d_targetDof.getValue()[0]) Fx(i0++) = T[0];
      if (d_targetDof.getValue()[1]) Fx(i0++) = T[1];
      if (d_targetDof.getValue()[2]) Fx(i0++) = T[2];

      Vector3 euler = R.toEulerVector();

      if (d_targetDof.getValue()[3]) Fx(i0++) = euler[0];
      if (d_targetDof.getValue()[4]) Fx(i0++) = euler[1];
      if (d_targetDof.getValue()[5]) Fx(i0++) = euler[2];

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



//  types::MatrixXd pinvDamped(const types::MatrixXd& J, const types::VectorXd& damping) {
//      size_t                            redundant_dofs     = std::max(J.rows(), J.cols());
//      size_t                            non_redundant_dofs = std::min(J.rows(), J.cols());
//      Eigen::JacobiSVD<types::MatrixXd> svd;
//      svd.compute(J, Eigen::ComputeFullU | Eigen::ComputeFullV);
//      types::MatrixXd sigma = types::MatrixXd::Zero(redundant_dofs, redundant_dofs);
//      for (int k = 0; k < non_redundant_dofs; k++) {
//          if (svd.singularValues()[k] != 0) {
//              sigma(k, k) = svd.singularValues()[k] / (svd.singularValues()[k] * svd.singularValues()[k] + damping[k]);
//          }
//      }
//      types::MatrixXd invJp = svd.matrixV() * sigma * svd.matrixU().transpose();

//      return invJp;
//  }

};

}
