#pragma once

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <assist/core/model/nodes/TaskNode.h>
#include <assist/core/type/Vec.h>
#include <assist/robot/RobotModel.h>
#include <assist/core/model/TaskPolicy.h>

namespace assist::robot::kinematics {

class InverseIterativeRobot : public core::TaskNode {
public:

//    typedef std::vector<bool> Vec6b;

//    typedef core::Vec<MODEL::size(),double> Joint;
//    typedef core::Vec<6,bool> TargetDof;
//    typedef core::Vec<MODEL::size(),bool> JointDof;

    Params<unsigned> d_maxIt;
    Params<double> d_translationError;
    Params<double> d_rotationError;
    Params<double> d_dx;

    Params<std::vector<bool> > d_targetDof;
    Params<std::vector<bool> > d_jointDof;

    DataLinkIn<RobotJoints> d_inJoints;
    DataLinkIn<RobotModel> d_model;
    DataLinkIn<Rigid> d_targetPos;

    DataOut<RobotJoints> d_outJoint;

//    DataCallback c_joint;
//
    InverseIterativeRobot()
    : d_maxIt(initParams(&d_maxIt, (unsigned) 100, "maxIteration", "max Iteration for inverse model"))
    , d_translationError(initParams(&d_translationError, 0.001, "translationError", "Translation error for inverse model"))
    , d_rotationError(initParams(&d_rotationError, 0.0001, "rotationError", "Rotation error for inverse model"))
    , d_dx(initParams(&d_dx, 0.001, "dx", "Dx used to build the Jacobian"))
    , d_targetDof(initParams(&d_targetDof, "targetDof", "Target Dofs"))
    , d_jointDof(initParams(&d_jointDof, "jointDof", "Target Dofs"))

    , d_inJoints(initLink(&d_inJoints, "inJoint", "Joint input (used as initialization)"))
    , d_model(initLink(&d_model, "model", "Link to the model"))
    , d_targetPos(initLink(&d_targetPos, "targetPos", "Input target position"))

    , d_outJoint(initDataOut(&d_outJoint, "outJoint", "Joint Dofs")) {
        installTask("install", [this](core::TaskEvent*) {
            RobotJoints & joints = d_outJoint.beginEdit();
            joints.resize(d_model.getValue().size()-1);
            for (unsigned i=0;i<d_model.getValue().size()-1;i++) joints[i] = 0;
            d_outJoint.endEdit();
        })
        .addRequirements(core::TaskRequirement_Connected::create({&d_model}))
        .addInputs(core::TaskInput_OnTaskValidation::create())
        ;


        installTask("computeInversKinematics", std::bind(&InverseIterativeRobot::inverseKinematics,this,std::placeholders::_1))
        .addRequirements(core::TaskRequirement_Connected::create({&d_model,&d_targetPos}))
        .addInputs(core::TaskInput_OnTaskValidation::create())
        .addInputs(core::TaskInput_OnModification::create({&d_targetPos}))
        ;

//        c_joint.addInput(&d_inPosition);
//        c_joint.signal_modification.add_callback(std::bind(&InverseRobot::updateJoints,this));

    }

    void inverseKinematics(core::TaskEvent *) {
        auto & pos = d_targetPos.getValue();
        RobotJoints q;
        q.resize(d_model.getValue().size());
        if (d_inJoints.isConnected() && d_inJoints.getValue().size() == d_model.getValue().size()) {
            for (unsigned i=0;i<d_model.getValue().size();i++) q[i] = d_inJoints.getValue()[0];
        } else {
            for (unsigned i=0;i<d_model.getValue().size();i++) q[i] = 0;
        }


        std::vector<bool> jointDof = d_jointDof.getValue();
        std::vector<bool> targetDof = d_targetDof.getValue();

        jointDof.resize(d_model.getValue().size(),true);
        targetDof.resize(d_model.getValue().size(),true);


        iterativeInverseModel(pos.getCenter(),pos.getOrientation(),
                              q,jointDof,targetDof,
                              d_dx.getValue(),d_maxIt.getValue(),
                              d_translationError.getValue(),d_rotationError.getValue());

        d_outJoint.setValue(q);


    }


    Eigen::MatrixXd jacobian( const RobotJoints & q, const Vector3 & eePosition, const Quat & eeOrientation, const std::vector<bool> &jointDof,  const std::vector<bool> &targetCartesianDof, const double d_x)
    {

        int JLin = 0, JCol = 0;

        for (unsigned i = 0; i < d_model.getValue().size(); ++i) {
            if (targetCartesianDof[i]) ++JLin;
            if (jointDof[i]) ++JCol;
        }
        Eigen::MatrixXd J(JLin, JCol);

        // End Effector
        Eigen::VectorXd q2(d_model.getValue().size());
        for (unsigned i = 0; i < d_model.getValue().size(); i++) q2[i] = q[i];

        //      double dx = 0.001;
        //      this->get_parameter("dx", dx);

        Quat invTargetOrientation = eeOrientation.inverse();

        // Loop to implement next column of J
        int j0 = 0;
        for (unsigned j = 0; j < d_model.getValue().size(); ++j) {
            if (! jointDof[j]) continue;
            q2[j] += d_x;
//            q2[j] += d_x[j];
            Rigid eeRigid = d_model.getValue().directModel(q2);
            Vector3 ee_pos  = eeRigid.getCenter();
            Quat ee_Quat = eeRigid.getOrientation();

            Vector3 trans_error = eePosition - ee_pos;
            Quat rot_error = ee_Quat * invTargetOrientation;

            Eigen::VectorXd jline = eigenVector(d_model.getValue().size(),trans_error, rot_error,targetCartesianDof);

            for (int i = 0; i < JLin; ++i) {
//                J(i, j0) = jline(i) / d_x[j];
                J(i, j0) = jline(i) / d_x;
            }

            q2[j] = q[j];
            ++j0;
        }

        return J;
    }

    bool iterativeInverseModel(const Vector3 & targetPosition, const Quat & targetOrientation, RobotJoints &q,const std::vector<bool> &jointDof, const std::vector<bool> &targetCartesianDof,double d_x, unsigned maxIt = 100, double translationError = 0.001, double rotationError = 0.0001)
    {

        Quat invTargetOrientation = targetOrientation.inverse();

        double tr_error,rotError;
        unsigned it = 0;
        while (it < maxIt)
        {
            for (unsigned i = 0; i < d_model.getValue().size(); ++i)
            {
                auto limit = d_model.getValue().getJointLimit(i);
                if (q[i]<std::get<0>(limit)) q[i]=std::get<0>(limit);
                else if (q[i]>std::get<1>(limit)) q[i]=std::get<1>(limit);
            }


            Rigid eeRigid = d_model.getValue().directModel(q);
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
            Eigen::MatrixXd J    = jacobian(q, eePosition, eeOrientation, jointDof, targetCartesianDof, d_x);
            Eigen::MatrixXd invJ = pinv(J);

            // Problem Resolution
            Eigen::VectorXd Fx  = eigenVector(d_model.getValue().size(),trError, rot_error,targetCartesianDof);
            Eigen::VectorXd mdq = invJ * Fx;  // mdq = -dq

            int disp = 0;
            for (unsigned i = 0; i < d_model.getValue().size(); ++i)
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


    inline double computeTranslationError(const Vector3 & v, const std::vector<bool> & targetCartesianDof)
    {
        double t = 0.0;
        if (targetCartesianDof[0]) t += v[0] * v[0];
        if (targetCartesianDof[1]) t += v[1] * v[1];
        if (targetCartesianDof[2]) t += v[2] * v[2];
        return t;
    }

    inline double computeRotationError(const Quat & R, const std::vector<bool> & targetCartesianDof)
    {
        Vector3 euler = R.toEulerVector();

        double error = 0.0;
        if (targetCartesianDof[3]) error += fabs(euler[0]);
        if (targetCartesianDof[4]) error += fabs(euler[1]);
        if (targetCartesianDof[5]) error += fabs(euler[2]);

        return error;
    }

    inline Eigen::VectorXd eigenVector(unsigned nbDofs, const Vector3 & T, const Quat & R, const std::vector<bool> & targetCartesianDof)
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

//
//    void updateJoints() {
//        Rigid inPos = d_inPosition.getValue();
//
//        Joint & outJoint = *d_outJoints.beginEdit();
//        outJoint = d_inJoints.getValue();
//        iterativeInverseModel(inPos.getCenter(),inPos.getOrientation(),outJoint);
//        d_outJoints.endEdit();
//    }
//
//    inline Rigid directModel(const Joint & q) {
//        Rigid T = Rigid(Vector3(0,0,0), Quat(0,0,0,1));
//        for (unsigned i = 0; i < MODEL::size(); i++) {
//            T *= getLinkTransformation(i,q[i]);
//        }
//
//        return T;
//    }
//
//    inline Rigid getLinkTransformation(unsigned i, double q) {
//      double theta = MODEL::getTheta(i);
//      double alpha = MODEL::getAlpha(i);
//      double offset = MODEL::getOffset(i);
//      double length = MODEL::getLength(i);
//
//      const double dh_ct = cos(theta);
//      const double dh_st = sin(theta);
//      const double dh_ca = cos(alpha);
//      const double dh_sa = sin(alpha);
//      const double dh_a = offset;
//      const double dh_d = length;
//
//      const double ct = cos(q);
//      const double st = sin(q);
//
//      Matrix3 M;
//      Vector3 position;
//
//      if (! MODEL::isModified()) { //// THIS IS THE NORMAL VERSION OF DH
//        M(0,0) =  dh_ct*ct + (-dh_st*dh_ca)*st;
//        M(0,1) = -dh_ct*st + (-dh_st*dh_ca)*ct;
//        M(0,2) =  dh_st*dh_sa;
//
//        M(1,0) =  dh_st*ct + (dh_ct*dh_ca)*st;
//        M(1,1) = -dh_st*st + (dh_ct*dh_ca)*ct;
//        M(1,2) = -dh_ct*dh_sa;
//
//        M(2,0) =  0*ct + dh_sa*st;
//        M(2,1) = -0*st + dh_sa*ct;
//        M(2,2) =  dh_ca;
//
//        position[0] =  dh_a*dh_ct;
//        position[1] =  dh_a*dh_st;
//        position[2] =  dh_d;
//      } else { //// THIS IS THE MODIFIED VERSION OF DH
//        M(0,0) =   ct*dh_ct - st*dh_st;
//        M(0,1) = -(st * dh_ct + dh_st*ct) * dh_ca;
//        M(0,2) =  (st * dh_ct + dh_st*ct) * dh_sa;
//
//        M(1,0) = st * dh_ct + dh_st*ct;
//        M(1,1) =  (ct*dh_ct - st*dh_st) * dh_ca;
//        M(1,2) = -(ct*dh_ct - st*dh_st) * dh_sa;
//
//        M(2,0) = 0;
//        M(2,1) = dh_sa;
//        M(2,2) = dh_ca;
//
//        position[0] = dh_d * (ct * dh_ct - st * dh_st);
//        position[1] = dh_d * (st * dh_ct + dh_st * ct);
//        position[2] = dh_a;
//      }
//
//      ///THE FOLLOWING IS EQUIVALENT TO THE PREVIOUS ONE BUT MORE EFFICIENT ==> IT SHOULD BE THE FINAL CODE
//
////      double dhm_ct = cos(q + theta);
////      double dhm_st = sin(q + theta);
//
////      M(0,0) = dhm_ct;
////      M(0,1) = -dhm_st * dh_ca;
////      M(0,2) = dhm_st * dh_sa;
//
////      M(1,0) = dhm_st;
////      M(1,1) = dhm_ct * dh_ca;
////      M(1,2) = -dhm_ct * dh_sa;
//
////      M(2,0) = 0;
////      M(2,1) = dh_sa;
////      M(2,2) = dh_ca;
//
////      position[0] = dh_d * dhm_ct;
////      position[1] = dh_d * dhm_st;
////      position[2] = dh_a;
//
////      for (unsigned j=0;j<3;j++) {
////          for (unsigned i=0;i<3;i++)
////              std::cout << M(j,i) << " ";
////          std::cout << std::endl;
////      }
//
////      std::cout << std::endl;
////      std::cout << std::endl;
//
//      Quat orientation;
//      orientation.fromMatrix(M);
//
//      return Rigid(position,orientation);
//  }
//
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
//  inline double computeTranslationError(const Vector3 & v, const TargetDof & targetDof) {
//      double t = 0.0;
//      if (targetDof[0]) t += v[0] * v[0];
//      if (targetDof[1]) t += v[1] * v[1];
//      if (targetDof[2]) t += v[2] * v[2];
//      return t;
//  }
//
//  inline double computeRotationError(const Quat & R) {
//      Vector3 euler = R.toEulerVector();
//
////      std::cout << "ANGLE X=" << euler[0] << " ANGLE Y=" << euler[1] << " ANGLE Z=" << euler[2] << std::endl;
//
//      double error = 0.0;
//      if (d_targetDof.getValue()[3]) error += fabs(euler[0]);
//      if (d_targetDof.getValue()[4]) error += fabs(euler[1]);
//      if (d_targetDof.getValue()[5]) error += fabs(euler[2]);
//
//      return error;
////      double d0 = (d_targetDof.getValue()[3]) ? cos(euler[0]) : 1.0;
////      double d1 = (d_targetDof.getValue()[4]) ? cos(euler[1]) : 1.0;
////      double d2 = (d_targetDof.getValue()[5]) ? cos(euler[2]) : 1.0;
//
////      double a = 0.5 * (d0 + d1 + d2 - 1);
//
////      if (a > 1.0) a = 1.0;
////      else if (a < -1.0) a = -1.0;
//
////      return acos(a);
//  }
//
//  inline Eigen::VectorXd eigenVector(const Vector3 & T, const Quat & R) {
//      int JLin = 0;
//      for (unsigned i = 0; i < MODEL::size(); ++i) {
//          if (d_targetDof.getValue()[i]) JLin++;
//      }
//
//      Eigen::VectorXd Fx(JLin);
//
//      int i0 = 0;
//      if (d_targetDof.getValue()[0]) Fx(i0++) = T[0];
//      if (d_targetDof.getValue()[1]) Fx(i0++) = T[1];
//      if (d_targetDof.getValue()[2]) Fx(i0++) = T[2];
//
//      Vector3 euler = R.toEulerVector();
//
//      if (d_targetDof.getValue()[3]) Fx(i0++) = euler[0];
//      if (d_targetDof.getValue()[4]) Fx(i0++) = euler[1];
//      if (d_targetDof.getValue()[5]) Fx(i0++) = euler[2];
//
//      return Fx;
//  }
//
//  inline Eigen::MatrixXd pinv(const Eigen::MatrixXd& J) {
//      size_t non_redundant_dofs = std::min(J.rows(), J.cols());
//      Eigen::JacobiSVD<Eigen::MatrixXd> svd;
//      svd.compute(J, Eigen::ComputeThinU | Eigen::ComputeThinV);
//      Eigen::MatrixXd sigma = Eigen::MatrixXd::Zero(non_redundant_dofs, non_redundant_dofs);
//      for (size_t k = 0; k < non_redundant_dofs; k++) {
//          if (svd.singularValues()[k] > 0.00001)
//              sigma(k, k) = 1 / svd.singularValues()[k];
//          else
//              sigma(k, k) = 0;
//      }
//
//      Eigen::MatrixXd invJp = svd.matrixV() * sigma * svd.matrixU().transpose();
//
//      return invJp;
//  }
//
//
//
////  types::MatrixXd pinvDamped(const types::MatrixXd& J, const types::VectorXd& damping) {
////      size_t                            redundant_dofs     = std::max(J.rows(), J.cols());
////      size_t                            non_redundant_dofs = std::min(J.rows(), J.cols());
////      Eigen::JacobiSVD<types::MatrixXd> svd;
////      svd.compute(J, Eigen::ComputeFullU | Eigen::ComputeFullV);
////      types::MatrixXd sigma = types::MatrixXd::Zero(redundant_dofs, redundant_dofs);
////      for (int k = 0; k < non_redundant_dofs; k++) {
////          if (svd.singularValues()[k] != 0) {
////              sigma(k, k) = svd.singularValues()[k] / (svd.singularValues()[k] * svd.singularValues()[k] + damping[k]);
////          }
////      }
////      types::MatrixXd invJp = svd.matrixV() * sigma * svd.matrixU().transpose();
//
////      return invJp;
////  }
//
};

}
