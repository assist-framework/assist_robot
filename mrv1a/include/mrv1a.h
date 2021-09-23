#pragma once

#include <BaseRobot.h>

namespace robot {

class MRV1A : public BaseRobot {
public:



    struct MRVA1Denavit {
        const double Theta[6] = {0.0, -M_PI / 2, M_PI / 2, 0.0, 0.0, 0.0};
        const double Offset[6] = {300.0, 0.0, 0.0, 160.0, 0.0, 72.0};
        const double Length[6] = {0.0, 250.0, -90.0, 0.0, 0.0, 0.0};
        const double Alpha[6] = {-M_PI / 2, 0.0, M_PI / 2, -M_PI / 2, M_PI / 2, 0.0};

        const double MinValues[6] = {-150.0 * M_PI / 180.0, -42.0 * M_PI / 180.0, 60.0 * M_PI / 180.0,
                                     -160.0 * M_PI / 180.0, -90.0 * M_PI / 180.0, -200.0 * M_PI / 180.0};
        const double MaxValues[6] = {150.0 * M_PI / 180.0, 80.0 * M_PI / 180.0, 155.0 * M_PI / 180.0,
                                     160.0 * M_PI / 180.0, 90.0 * M_PI / 180.0, 200.0 * M_PI / 180.0};
    };

//    unsigned getNbJoints() override { return 6; }

    double getTheta(unsigned i) override {
      MRVA1Denavit model;
      return model.Theta[i];
    }

    double getOffset(unsigned i) override {
      MRVA1Denavit model;
      return model.Offset[i];
    }

    double getLength(unsigned i) override {
      MRVA1Denavit model;
      return model.Length[i];
    }

    double getAlpha(unsigned i) override {
      MRVA1Denavit model;
      return model.Alpha[i];
    }

    double getMinValues(unsigned i) override {
      MRVA1Denavit model;
      return model.MinValues[i];
    }

    double getMaxValues(unsigned i) override {
      MRVA1Denavit model;
      return model.MaxValues[i];
    }

    MRV1A(const rclcpp::NodeOptions &options) : BaseRobot(options) {}

    Eigen::VectorXd inverseModel(const Eigen::Vector3d & targetPosition, const Eigen::Quaterniond & targetOrientation) {
        Eigen::VectorXd jointAngles = m_actualJoints;
        Eigen::Matrix<bool,6,1> targetDof;
        Eigen::Matrix<bool,6,1> totalDof;

        targetDof << true, true, true, true, true, true;
        totalDof << true, true, true, true, true, true;

        jointAngles                 = iterativeInverseModel(targetPosition, targetOrientation, jointAngles,targetDof, totalDof);
        jointAngles                 = wrapAngles(jointAngles);
        return jointAngles;
    }

    Eigen::VectorXd wrapAngles(const Eigen::VectorXd& angles) {
        Eigen::VectorXd wrappedAngles = angles;
        // Unwrap resulting angles
        for (unsigned i = 0; i < 6; i++) {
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

    Eigen::VectorXd iterativeInverseModel(const Eigen::Vector3d& targetPosition, const Eigen::Quaterniond& targetOrientation, Eigen::VectorXd q, const Eigen::Matrix<bool,6,1> & targetDof, const Eigen::Matrix<bool,6,1> & totalDof) {
        unsigned it     = 0;
        double tr_error = 0.0;
        double rotError = 0.0;
        // Vec6d old_q = q;
        Eigen::Vector3d eePosition;
        Eigen::Quaterniond eeOrientation;
        Eigen::Quaterniond invTargetOrientation = targetOrientation.inverse();

        unsigned maxIt = 100;
        this->get_parameter("maxIteration", maxIt);

        double translationError = 0.001;
        this->get_parameter("epsilon", translationError);

        double rotationError = 0.0001;
        this->get_parameter("rotationError", rotationError);

        while (it < maxIt) {
            Rigid eeRigid = directModel(q);
            eePosition    = eeRigid.center;
            eeOrientation = eeRigid.orientation;

            // Error calculations:
            Eigen::Vector3d trError = targetPosition - eePosition;
            tr_error      = trError.norm();
            // tr_error= computeTranslationError(trError, targetDof);
            Eigen::Quaterniond rot_error = eeOrientation * invTargetOrientation;
            rotError       = computeRotationError(rot_error, targetDof);

            if (tr_error < translationError && rotError < rotationError) {
                return q;
            }
            // Jacobian Computation:
            Eigen::MatrixXd J    = jacobian(q, eePosition, eeOrientation, targetDof, totalDof);
            Eigen::MatrixXd invJ = pinv(J);

            // Problem Resolution
            Eigen::VectorXd Fx  = eigenVector(trError, rot_error, targetDof);
            Eigen::VectorXd mdq = invJ * Fx;  // mdq = -dq

            int disp = 0;
            for (int i = 0; i < 6; ++i) {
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
    Eigen::MatrixXd jacobian(const Eigen::VectorXd& q, const Eigen::Vector3d& eePosition, const Eigen::Quaterniond & eeOrientation, const Eigen::Matrix<bool,6,1>& targetDof, const Eigen::Matrix<bool,6,1>& totalDof) {
        double dx = 0.001;
        this->get_parameter("dx", dx);

        int JLin = 0, JCol = 0;

        for (int i = 0; i < 6; ++i) {
            if (targetDof[i]) ++JLin;
            if (totalDof[i]) ++JCol;
        }
        Eigen::MatrixXd J(JLin, JCol);

        // End Effector
        Eigen::Vector3d ee_pos = eePosition;
        Eigen::Quaterniond ee_Quat = eeOrientation;
        Eigen::VectorXd q2;
        q2.resize(6);
        for (int i = 0; i < 6; i++) q2[i] = q[i];

        // Loop to implement next column of J
        int j0 = 0;
        for (int j = 0; j < 6; ++j) {
            if (totalDof[j]) {
                q2[j] += dx;
                Rigid eeRigid = directModel(q2);
                ee_pos  = eeRigid.center;
                ee_Quat = eeRigid.orientation;

                Eigen::Vector3d trans_error = eePosition - ee_pos;
                // Eigen::Quaterniond rot_error = (eeOrientation.inverse()) * ee_Quat; //old version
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

    double computeTranslationError(const Eigen::Vector3d& v, const Eigen::Matrix<bool,6,1>& targetDof) {
        double t = 0.0;
        if (targetDof[0]) t += v[0] * v[0];
        if (targetDof[1]) t += v[1] * v[1];
        if (targetDof[2]) t += v[2] * v[2];
        return t;
    }

    double computeRotationError(const Eigen::Quaterniond& R, const Eigen::Matrix<bool,6,1>& targetDof) {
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

    Eigen::VectorXd eigenVector(const Eigen::Vector3d& T, const Eigen::Quaterniond & R, const Eigen::Matrix<bool,6,1>& targetDof) {
        int JLin = 0;
        for (int i = 0; i < 6; ++i) {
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



protected:
    Eigen::VectorXd m_actualJoints;
};

}
