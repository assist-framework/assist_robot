#pragma once

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <ros2_robot/Rigid.h>
#include <sofa/core/objectmodel/BaseObject.h>
#include <GL/gl.h>

namespace ros2::robot {

template<class MODEL>
class RobotInterface : public sofa::core::objectmodel::BaseObject {
public:
    typedef sofa::type::Vec<MODEL::size(),double> Joint;
    typedef sofa::type::Vec<6,bool> TargetDof;
    typedef sofa::type::Vec<MODEL::size(),bool> JointDof;

    sofa::Data<unsigned> d_maxIt;
    sofa::Data<double> d_translationError;
    sofa::Data<double> d_rotationError;
    sofa::Data<double> d_dx;

    sofa::Data<sofa::type::Vec<6,bool> > d_targetDof;
    sofa::Data<sofa::type::Vec<MODEL::size(),bool> > d_jointDof;

    sofa::Data<Joint> d_actualJoints;

    RobotInterface()
    : d_maxIt(initData(&d_maxIt, (unsigned) 100, "maxIteration", "max Iteration for inverse model"))
    , d_translationError(initData(&d_translationError, 0.001, "translationError", "Translation error for inverse model"))
    , d_rotationError(initData(&d_rotationError, 0.0001, "rotationError", "Rotation error for inverse model"))
    , d_dx(initData(&d_dx, 0.001, "dx", "Dx used to build the Jacobian"))
    , d_targetDof(initData(&d_jointDof, sofa::type::Vec<6,bool>(true), "targetDof", "Target Dofs"))
    , d_jointDof(initData(&d_jointDof, sofa::type::Vec<MODEL::size(),bool>(true), "jointDof", "Joint Dofs"))
    , d_actualJoints(initData(&d_actualJoints, "actualJoints", "Actual Joints of the robot"))
    {}


    void internalBBox(sofa::type::BoundingBox & res, unsigned meshId, const Rigid & M1) {
        const double * X = MODEL::getMeshPositions(meshId);
        unsigned szX = MODEL::getMeshPositionSize(meshId);

        for (unsigned j=0;j<szX;j+=3) {
            Eigen::Vector3d pos(X[j],X[j+1],X[j+2]);
            Eigen::Vector3d pos_in_space = M1.orientation * pos + M1.center;
            res.include(sofa::type::Vector3(pos_in_space[0],pos_in_space[1],pos_in_space[2]));
        }
    }

    void computeBBox(sofa::type::BoundingBox & bbox) override {
        Rigid T;

        internalBBox(bbox,0,T);
        for (unsigned i=0;i<MODEL::size();i++) {
            Rigid M1 = directModel(d_actualJoints.getValue());

            T.center = T.center + T.orientation * M1.center;
            T.orientation = T.orientation * M1.orientation;

            internalBBox(bbox,i+1,T);
        }
    }

    void draw_mesh(unsigned meshId) {
        const double * position = MODEL::getMeshPositions(meshId);
        unsigned ntriangles = MODEL::getMeshTriangleSize(meshId);
        const unsigned * triangles = MODEL::getMeshTriangles(meshId);

        glVertexPointer(3, GL_DOUBLE, 0, position);
        glDrawElements(GL_TRIANGLES, ntriangles, GL_UNSIGNED_INT, triangles);
    }

    void draw(const sofa::core::visual::VisualParams * /*flag*/) override {
        glMatrixMode(GL_MODELVIEW);
        glPushMatrix();

//          glDisable(GL_LIGHTING);
//        glEnable(GL_LIGHTING);
//        glEnable(GL_CULL_FACE);
//        glDisable(GL_LIGHTING);
//        glDisable(GL_CULL_FACE);

        glColor3f(1.0,1.0,1.0);

        draw_mesh(0);
        for (unsigned i=0;i<MODEL::size();i++) {
            Rigid M1 = directModel(d_actualJoints.getValue());

//            std::cout << i << "=" << M1.orientation.x() << " "<< M1.orientation.y() << " "<< M1.orientation.z() << " "<< M1.orientation.w() << std::endl;

            double N[4][4];
            writeOpenGlMatrix(M1,(double*)N);
            glMultMatrixd((double*)N);
            draw_mesh(i+1);
        }

        glPopMatrix();
//        glDisable(GL_LIGHTING);
    }

    void writeOpenGlMatrix(Rigid R, double * res) const {
      Eigen::Matrix3d M = R.orientation.toRotationMatrix();
      for (unsigned j=0;j<3;j++) {
          for (unsigned i=0;i<3;i++)
              res[i*4+j] = M(j,i);
      }

      res[3*4+0]=R.center(0);
      res[3*4+1]=R.center(1);
      res[3*4+2]=R.center(2);

      res[0*4+3]=0;
      res[1*4+3]=0;
      res[2*4+3]=0;
      res[3*4+3]=1;
    }

    inline Rigid directModel(const Joint & q) {
        Rigid T = Rigid(Eigen::Vector3d(0,0,0), Eigen::Quaterniond(1,0,0,0));
        for (unsigned i = 0; i < MODEL::size(); i++) T *= RobotInterface::getLinkTransformation(MODEL::getTheta(i),
                                                                                           MODEL::getAlpha(i),
                                                                                           MODEL::getOffset(i),
                                                                                           MODEL::getLength(i),
                                                                                           q[i]);
        return T;
    }

    inline Rigid getLinkTransformation(double theta, double alpha, double offset, double length, double q) {
        std::cout << theta << " " << alpha << " " << offset << " " << length << " " << q << std::endl;
      const double dh_ct = cos(theta);
      const double dh_st = sin(theta);
      const double dh_ca = cos(alpha);
      const double dh_sa = sin(alpha);
      const double dh_a = offset;
      const double dh_d = length;

      const double ct = cos(q);
      const double st = sin(q);

      Eigen::Matrix3d M;
      Eigen::Vector3d position;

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

      Eigen::Quaterniond orientation(M);

      std::cout << orientation.x() << " "<< orientation.y() << " "<< orientation.z() << " "<< orientation.w() << std::endl;

      return Rigid(position,orientation);
  }

  Joint iterativeInverseModel(const Eigen::Vector3d& targetPosition, const Eigen::Quaterniond& targetOrientation,Joint q) {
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

      while (it < d_maxIt.getValue()) {
          Rigid eeRigid = directModel(q);
          Eigen::Vector3d eePosition = eeRigid.center;
          Eigen::Quaterniond eeOrientation = eeRigid.orientation;

          // Error calculations:
          Eigen::Vector3d trError = targetPosition - eePosition;
          tr_error      = trError.norm();
          // tr_error= computeTranslationError(trError, targetDof);
          Eigen::Quaterniond rot_error = eeOrientation * invTargetOrientation;
          rotError       = computeRotationError(rot_error);

          if (tr_error < d_translationError.getValue() && rotError < d_rotationError.getValue()) return q;

          // Jacobian Computation:
          Eigen::MatrixXd J    = jacobian(q, eePosition, eeOrientation);
          Eigen::MatrixXd invJ = pinv(J);

          // Problem Resolution
          Eigen::VectorXd Fx  = eigenVector(trError, rot_error);
          Eigen::VectorXd mdq = invJ * Fx;  // mdq = -dq

          int disp = 0;
          for (unsigned i = 0; i < MODEL::size(); ++i) {
              if (d_jointDof.getValue()[i]) {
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
  inline Eigen::MatrixXd jacobian(const Joint & q, const Eigen::Vector3d& eePosition, const Eigen::Quaterniond & eeOrientation) {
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

      // Loop to implement next column of J
      int j0 = 0;
      for (unsigned j = 0; j < MODEL::size(); ++j) {
          if (d_jointDof.getValue()[j]) {
              q2[j] += d_dx.getValue();
              Rigid eeRigid = directModel(q2);
              Eigen::Vector3d ee_pos  = eeRigid.center;
              Eigen::Quaterniond ee_Quat = eeRigid.orientation;

              Eigen::Vector3d trans_error = eePosition - ee_pos;
              Eigen::Quaterniond rot_error = ee_Quat * eeOrientation.inverse();

              Eigen::VectorXd jline = eigenVector(trans_error, rot_error);

              for (int i = 0; i < JLin; ++i) {
                  J(i, j0) = jline(i) / d_dx.getValue();
              }

              q2[j] = q[j];
              ++j0;
          }
      }
      return J;
  }

  inline double computeTranslationError(const Eigen::Vector3d& v, const TargetDof & targetDof) {
      double t = 0.0;
      if (targetDof[0]) t += v[0] * v[0];
      if (targetDof[1]) t += v[1] * v[1];
      if (targetDof[2]) t += v[2] * v[2];
      return t;
  }

  inline double computeRotationError(const Eigen::Quaterniond& R) {
      Eigen::Vector3d euler = toEulerVector(R);

      double d0 = (d_targetDof.getValue()[3]) ? cos(euler[0]) : 1.0;
      double d1 = (d_targetDof.getValue()[4]) ? cos(euler[1]) : 1.0;
      double d2 = (d_targetDof.getValue()[5]) ? cos(euler[2]) : 1.0;

      double a = 0.5 * (d0 + d1 + d2 - 1);

      if (a > 1.0)
          a = 1.0;
      else if (a < -1.0)
          a = -1.0;

      return acos(a);
  }

  inline Eigen::VectorXd eigenVector(const Eigen::Vector3d& T, const Eigen::Quaterniond & R) {
      int JLin = 0;
      for (unsigned i = 0; i < MODEL::size(); ++i) {
          if (d_targetDof.getValue()[i]) JLin++;
      }

      Eigen::VectorXd Fx(JLin);

      int i0 = 0;
      if (d_targetDof.getValue()[0]) Fx(i0++) = T[0];
      if (d_targetDof.getValue()[1]) Fx(i0++) = T[1];
      if (d_targetDof.getValue()[2]) Fx(i0++) = T[2];

      Eigen::Vector3d euler = toEulerVector(R);

      if (d_targetDof.getValue()[3]) Fx(i0++) = euler[0];
      if (d_targetDof.getValue()[4]) Fx(i0++) = euler[1];
      if (d_targetDof.getValue()[5]) Fx(i0++) = euler[2];

      return Fx;
  }

  inline Eigen::Vector3d toEulerVector(const Eigen::Quaterniond & Q) {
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

};

}
