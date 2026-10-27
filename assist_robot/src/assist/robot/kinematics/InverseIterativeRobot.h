#pragma once

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <assist/core/model/nodes/SimpleTaskNode.h>
#include <assist/core/type/Vec.h>
#include <assist/robot/RobotModel.h>
#include <assist/core/model/tasks/TaskRequirements.h>
#include <vector>
#include <iostream>
#include <iomanip>

namespace assist::robot::kinematics {

class InverseIterativeRobot : public core::SimpleTaskNode
                            , public core::TaskRequirement_Connected
                            , public core::TaskInput_OnTaskValidation
                            , public core::TaskInput_OnModification {
public:
    Params<unsigned> p_maxIt;
    Params<double> p_translationError;
    Params<double> p_rotationError;
    Params<double> p_dx;
    Params<std::vector<bool>> p_targetDof;
    Params<std::vector<bool>> p_jointDof;

    DataLinkIn<RobotJoints> l_inJoints;
    DataLinkIn<RobotModel> l_model;
    DataLinkIn<Rigid> l_targetPos;

    DataOut<RobotJoints> d_outJoint;
    DataOut<bool> d_converged;

    InverseIterativeRobot()
        : core::TaskRequirement_Connected(&l_model, &l_targetPos, &l_inJoints)
        , core::TaskInput_OnModification(&l_targetPos)
        , p_maxIt(_init(100u, "maxIteration", "Maximum iteration count for inverse model"))
        , p_translationError(_init(0.001, "translationError", "Translation error threshold"))
        , p_rotationError(_init(0.0001, "rotationError", "Rotation error threshold"))
        , p_dx(_init(0.001, "dx", "Step size for Jacobian computation"))
        , p_targetDof(_init("targetDof", "Target DOFs selection"))
        , p_jointDof(_init("jointDof", "Joint DOFs selection"))
        , l_inJoints(_init("inJoint", "Joint input for initialization"))
        , l_model(_init("model", "Reference to robot model"))
        , l_targetPos(_init("targetPos", "Desired target end-effector pose"))
        , d_outJoint(_init("outJoint", "Computed joint values, only updated when the inverse kinematics converged"))
        , d_converged(_init(false, "converged", "True if the last inverse kinematics converged"))
    {
        l_model.addConnectionCallback(core::make_trampoline<&InverseIterativeRobot::on_model_connection>(this));
    }


protected:

    void on_modification(core::TaskEvent_Modification* ) override {
        inverseKinematics();
    }

    void on_validation(core::TaskEvent_TaskValidation* ) override {
        inverseKinematics();
    }

    void on_model_connection(core::TaskEvent_Connection* ) {
        RobotJoints &q = d_outJoint.beginEdit();
        q.resize(l_model.getValue().size());
        d_outJoint.endEdit();
    }


private:
    // The solution is computed in a local copy: outJoint is only updated when the solver converged,
    // so a failed inverse kinematics never exposes wrong joint values (to a drawer or to a robot)
    inline void inverseKinematics() {
        const auto & pos = l_targetPos.getValue();
        RobotJoints q = d_outJoint.getValue();
        q.resize(l_model.getValue().size());

        if (l_inJoints.isConnected() && l_inJoints.getValue().size() == l_model.getValue().size()) {
            for (unsigned i = 0; i < l_model.getValue().size(); i++) q[i] = l_inJoints.getValue()[i];
        }

        std::vector<bool> jointDof = p_jointDof.getValue();
        std::vector<bool> targetDof = p_targetDof.getValue();

        jointDof.resize(l_model.getValue().size(), true);
        targetDof.resize(l_model.getValue().size(), true);

        bool converged = iterativeInverseModel(pos.getCenter(), pos.getOrientation(), q, jointDof, targetDof,
                                               p_dx.getValue(), p_maxIt.getValue(),
                                               p_translationError.getValue(), p_rotationError.getValue());

        if (converged) d_outJoint.setValue(q);
        else std::cout << "outJoint not updated (it keeps the last converged solution)" << std::endl;

        d_converged.setValue(converged);
    }

    Eigen::MatrixXd jacobian(const RobotJoints & q, const Vec3d & eePosition, const Quat & eeOrientation,
                             const std::vector<bool> &jointDof, const std::vector<bool> &targetDof, double d_x) {
        int JLin = 0, JCol = 0;
        for (unsigned i = 0; i < l_model.getValue().size(); ++i) {
            if (targetDof[i]) ++JLin;
            if (jointDof[i]) ++JCol;
        }
        Eigen::MatrixXd J(JLin, JCol);
        Eigen::VectorXd q2 = Eigen::VectorXd::Map(q.data(), q.size());
        Quat invTargetOrientation = eeOrientation.inverse();

        int j0 = 0;
        for (unsigned j = 0; j < l_model.getValue().size(); ++j) {
            if (!jointDof[j]) continue;
            q2[j] += d_x;
            Rigid eeRigid = l_model.getValue().directModel(q2);
            Vec3d ee_pos = eeRigid.getCenter();
            Quat ee_Quat = eeRigid.getOrientation();
            Vec3d trans_error = eePosition - ee_pos;
            Quat rot_error = ee_Quat * invTargetOrientation;
            Eigen::VectorXd jline = eigenVector(l_model.getValue().size(), trans_error, rot_error, targetDof);
            for (int i = 0; i < JLin; ++i) J(i, j0) = jline(i) / d_x;
            q2[j] = q[j];
            ++j0;
        }
        return J;
    }

    bool iterativeInverseModel(const Vec3d & targetPosition, const Quat & targetOrientation, RobotJoints &q,
                               const std::vector<bool> &jointDof, const std::vector<bool> &targetDof,
                               double d_x, unsigned maxIt = 100, double translationError = 0.001, double rotationError = 0.0001)
    {
        Quat invTargetOrientation = targetOrientation.inverse();
        double tr_error = 0.0, rotError = 0.0;
        unsigned it = 0;
        while (it < maxIt) {
            for (unsigned i = 0; i < l_model.getValue().size(); ++i) {
                auto limit = l_model.getValue().getJointLimit(i);
                if (q[i] < std::get<0>(limit)) q[i] = std::get<0>(limit);
                else if (q[i] > std::get<1>(limit)) q[i] = std::get<1>(limit);
            }

            Rigid eeRigid = l_model.getValue().directModel(q);
            Vec3d eePosition = eeRigid.getCenter();
            Quat eeOrientation = eeRigid.getOrientation();

            Vec3d trErrorVec = targetPosition - eePosition;
            tr_error = trErrorVec.norm();
            Quat rot_error = eeOrientation * invTargetOrientation;
            rotError = computeRotationError(rot_error, targetDof);

            if (tr_error < translationError && rotError < rotationError) {
                std::cout << std::setprecision(4) << "Converged q final:" << q << std::endl;
                return true;
            }

            Eigen::MatrixXd J = jacobian(q, eePosition, eeOrientation, jointDof, targetDof, d_x);
            Eigen::MatrixXd invJ = pinv(J);
            Eigen::VectorXd Fx = eigenVector(l_model.getValue().size(), trErrorVec, rot_error, targetDof);
            Eigen::VectorXd mdq = invJ * Fx;

            int disp = 0;
            for (unsigned i = 0; i < l_model.getValue().size(); ++i) {
                if (targetDof[i]) q[i] -= mdq(disp++);
            }
            it++;
        }

        std::cout << "No convergence after " << it << " iterations, TranslationError = " << tr_error
                  << " RotationError = " << rotError << std::endl;
        return false;
    }

    double computeRotationError(const Quat & R, const std::vector<bool> & targetDof) {
        Vec3d euler = R.toEulerVector();
        double error = 0.0;
        for (int i = 3; i < 6; ++i) {
            if (targetDof[i]) error += fabs(euler[i - 3]);
        }
        return error;
    }

    Eigen::VectorXd eigenVector(unsigned nbDofs, const Vec3d & T, const Quat & R, const std::vector<bool> & targetDof) {
        int JLin = 0;
        for (unsigned i = 0; i < nbDofs; ++i) if (targetDof[i]) ++JLin;
        Eigen::VectorXd Fx(JLin);
        int i0 = 0;
        for (int i = 0; i < 3; ++i) if (targetDof[i]) Fx(i0++) = T[i];
        Vec3d euler = R.toEulerVector();
        for (int i = 3; i < 6; ++i) if (targetDof[i]) Fx(i0++) = euler[i-3];
        return Fx;
    }

    Eigen::MatrixXd pinv(const Eigen::MatrixXd & J) {
        Eigen::JacobiSVD<Eigen::MatrixXd> svd(J, Eigen::ComputeThinU | Eigen::ComputeThinV);
        Eigen::MatrixXd sigma = Eigen::MatrixXd::Zero(svd.singularValues().size(), svd.singularValues().size());
        for (int k = 0; k < svd.singularValues().size(); ++k)
            sigma(k, k) = svd.singularValues()[k] > 1e-5 ? 1.0 / svd.singularValues()[k] : 0.0;
        return svd.matrixV() * sigma * svd.matrixU().transpose();
    }
};

} // namespace assist::robot::kinematics
