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
    Params<unsigned> d_maxIt;
    Params<double> d_translationError;
    Params<double> d_rotationError;
    Params<double> d_dx;
    Params<std::vector<bool>> d_targetDof;
    Params<std::vector<bool>> d_jointDof;

    DataLinkIn<RobotJoints> d_inJoints;
    DataLinkIn<RobotModel> d_model;
    DataLinkIn<Rigid> d_targetPos;

    DataOut<RobotJoints> d_outJoint;

    InverseIterativeRobot()
        : d_maxIt(_init(100u, "maxIteration", "Maximum iteration count for inverse model"))
        , d_translationError(_init(0.001, "translationError", "Translation error threshold"))
        , d_rotationError(_init(0.0001, "rotationError", "Rotation error threshold"))
        , d_dx(_init(0.001, "dx", "Step size for Jacobian computation"))
        , d_targetDof(_init("targetDof", "Target DOFs selection"))
        , d_jointDof(_init("jointDof", "Joint DOFs selection"))
        , d_inJoints(_init("inJoint", "Joint input for initialization"))
        , d_model(_init("model", "Reference to robot model"))
        , d_targetPos(_init("targetPos", "Desired target end-effector pose"))
        , d_outJoint(_init("outJoint", "Computed joint values for inverse kinematics"))
    {
        addRequirementsConnected({&d_model, &d_targetPos, &d_inJoints});
        addInputModification({&d_targetPos});
    }

    void init() override {
        RobotJoints & joints = d_outJoint.beginEdit();
        joints.resize(d_model.getValue().size()-1, 0);
        d_outJoint.endEdit();
    }

protected:

    void on_modification(core::TaskEvent_Modification* ) override {
        inverseKinematics();
    }

    void on_validation(core::TaskEvent_TaskValidation* ) override {
        inverseKinematics();
    }

private:
    inline void inverseKinematics() {
        const auto & pos = d_targetPos.getValue();
        RobotJoints q;
        q.resize(d_model.getValue().size());

        if (d_inJoints.isConnected() && d_inJoints.getValue().size() == d_model.getValue().size()) {
            for (unsigned i = 0; i < d_model.getValue().size(); i++) q[i] = d_inJoints.getValue()[i];
        }

        std::vector<bool> jointDof = d_jointDof.getValue();
        std::vector<bool> targetDof = d_targetDof.getValue();

        jointDof.resize(d_model.getValue().size(), true);
        targetDof.resize(d_model.getValue().size(), true);

        iterativeInverseModel(pos.getCenter(), pos.getOrientation(), q, jointDof, targetDof,
                              d_dx.getValue(), d_maxIt.getValue(),
                              d_translationError.getValue(), d_rotationError.getValue());

        d_outJoint.setValue(q);
    }

    Eigen::MatrixXd jacobian(const RobotJoints & q, const Vector3 & eePosition, const Quat & eeOrientation,
                             const std::vector<bool> &jointDof, const std::vector<bool> &targetDof, double d_x) {
        int JLin = 0, JCol = 0;
        for (unsigned i = 0; i < d_model.getValue().size(); ++i) {
            if (targetDof[i]) ++JLin;
            if (jointDof[i]) ++JCol;
        }
        Eigen::MatrixXd J(JLin, JCol);
        Eigen::VectorXd q2 = Eigen::VectorXd::Map(q.data(), q.size());
        Quat invTargetOrientation = eeOrientation.inverse();

        int j0 = 0;
        for (unsigned j = 0; j < d_model.getValue().size(); ++j) {
            if (!jointDof[j]) continue;
            q2[j] += d_x;
            Rigid eeRigid = d_model.getValue().directModel(q2);
            Vector3 ee_pos = eeRigid.getCenter();
            Quat ee_Quat = eeRigid.getOrientation();
            Vector3 trans_error = eePosition - ee_pos;
            Quat rot_error = ee_Quat * invTargetOrientation;
            Eigen::VectorXd jline = eigenVector(d_model.getValue().size(), trans_error, rot_error, targetDof);
            for (int i = 0; i < JLin; ++i) J(i, j0) = jline(i) / d_x;
            q2[j] = q[j];
            ++j0;
        }
        return J;
    }

    bool iterativeInverseModel(const Vector3 & targetPosition, const Quat & targetOrientation, RobotJoints &q,
                               const std::vector<bool> &jointDof, const std::vector<bool> &targetDof,
                               double d_x, unsigned maxIt = 100, double translationError = 0.001, double rotationError = 0.0001)
    {
        Quat invTargetOrientation = targetOrientation.inverse();
        double tr_error = 0.0, rotError = 0.0;
        unsigned it = 0;
        while (it < maxIt) {
            for (unsigned i = 0; i < d_model.getValue().size(); ++i) {
                auto limit = d_model.getValue().getJointLimit(i);
                if (q[i] < std::get<0>(limit)) q[i] = std::get<0>(limit);
                else if (q[i] > std::get<1>(limit)) q[i] = std::get<1>(limit);
            }

            Rigid eeRigid = d_model.getValue().directModel(q);
            Vector3 eePosition = eeRigid.getCenter();
            Quat eeOrientation = eeRigid.getOrientation();

            Vector3 trErrorVec = targetPosition - eePosition;
            tr_error = trErrorVec.norm();
            Quat rot_error = eeOrientation * invTargetOrientation;
            rotError = computeRotationError(rot_error, targetDof);

            if (tr_error < translationError && rotError < rotationError) {
                std::cout << std::setprecision(4) << "Converged q final:" << q << std::endl;
                return true;
            }

            Eigen::MatrixXd J = jacobian(q, eePosition, eeOrientation, jointDof, targetDof, d_x);
            Eigen::MatrixXd invJ = pinv(J);
            Eigen::VectorXd Fx = eigenVector(d_model.getValue().size(), trErrorVec, rot_error, targetDof);
            Eigen::VectorXd mdq = invJ * Fx;

            int disp = 0;
            for (unsigned i = 0; i < d_model.getValue().size(); ++i) {
                if (targetDof[i]) q[i] -= mdq(disp++);
            }
            it++;
        }

        std::cout << "No convergence after " << it << " iterations, TranslationError = " << tr_error
                  << " RotationError = " << rotError << std::endl;
        return false;
    }

    double computeRotationError(const Quat & R, const std::vector<bool> & targetDof) {
        Vector3 euler = R.toEulerVector();
        double error = 0.0;
        for (int i = 3; i < 6; ++i) {
            if (targetDof[i]) error += fabs(euler[i - 3]);
        }
        return error;
    }

    Eigen::VectorXd eigenVector(unsigned nbDofs, const Vector3 & T, const Quat & R, const std::vector<bool> & targetDof) {
        int JLin = 0;
        for (unsigned i = 0; i < nbDofs; ++i) if (targetDof[i]) ++JLin;
        Eigen::VectorXd Fx(JLin);
        int i0 = 0;
        for (int i = 0; i < 3; ++i) if (targetDof[i]) Fx(i0++) = T[i];
        Vector3 euler = R.toEulerVector();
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
