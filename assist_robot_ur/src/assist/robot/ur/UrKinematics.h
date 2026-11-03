#pragma once

#include <assist/core/type/RigidTypes.h>
#include <assist/core/type/Vec.h>
#include <assist/robot/RobotModel.h>

#include <Eigen/Dense>

#include <algorithm>
#include <array>
#include <cmath>
#include <utility>
#include <vector>

namespace assist::robot::ur {

// Calculations of the following of UrRobot, independent of the block and of the connection to the robot

inline constexpr double PERIOD = 0.002;   // s, RTDE period of the e-Series

// pose of the tool in the robot base frame, mm
struct Pose {
    Vec3d position;
    Quat orientation;
};

// target of the following, from the target received: re-alignment at the start, orientation kept if needed
struct Offset {
    bool relative = true, positionOnly = true;
    Vec3d position;     // tool - target at the start (robot frame)
    Quat orientation;   // target^-1 * tool at the start: rotations of the target applied to the tool
    Quat start;         // orientation of the tool at the start

    Pose apply(const Pose & target) const {
        Pose p;
        p.position = relative ? target.position + position : target.position;
        if (positionOnly) p.orientation = start;
        else p.orientation = relative ? target.orientation * orientation : target.orientation;
        p.orientation.normalize();
        return p;
    }
};

using Joints = std::array<double, 6>;

// limits of the joints, read on the robot (primary interface, configuration data)
struct JointLimits {
    Joints speed{M_PI, M_PI, M_PI, 2 * M_PI, 2 * M_PI, 2 * M_PI};   // rad/s (UR3e, until read on the robot)
    Joints acceleration{15, 15, 15, 15, 15, 15};                     // rad/s2
    Joints minPosition{-2 * M_PI, -2 * M_PI, -2 * M_PI, -2 * M_PI, -2 * M_PI, -2 * M_PI};
    Joints maxPosition{2 * M_PI, 2 * M_PI, 2 * M_PI, 2 * M_PI, 2 * M_PI, 2 * M_PI};
};

// inverse kinematics on the calibrated model (damped least squares), started from the previous joints: it stays
// on the same configuration of the arm
struct Ik {
    const RobotModel & model;
    static constexpr double ROT_WEIGHT = 100.0;   // mm per rad, to mix position and orientation errors
    static constexpr double DAMPING = 1.0;        // mm, damping of the least squares near singularities

    Rigid tool(const std::vector<double> & theta) const {
        return model.directModel(RobotJoints(Eigen::Map<const Eigen::VectorXd>(theta.data(), theta.size())));
    }

    Pose forward(const Joints & q) const {
        const Rigid T = tool(model.thetas(q.data(), q.size()));
        return Pose{T.getCenter(), T.getOrientation()};
    }

    // returns the remaining position (mm) and orientation (rad) errors. The joints are kept inside
    // [min + margin, max - margin]: a joint on its limit stays there, the others still reduce the error
    std::pair<double, double> solve(const Pose & target, Joints & q, const Joints & qMin, const Joints & qMax) const {
        double errPos = 0.0, errRot = 0.0;
        for (unsigned iteration = 0; iteration < 10; iteration++) {
            const std::vector<double> theta = model.thetas(q.data(), q.size());
            Vec3d axis[6], origin[6];
            for (unsigned i = 0; i < 6; i++) {
                const RobotModel::JointAxis a = model.jointAxis(i, theta);
                axis[i] = a.direction;
                origin[i] = a.origin;
            }
            const Rigid T = tool(theta);
            const Vec3d dp = target.position - T.getCenter();
            Quat d = target.orientation * T.getOrientation().inverse();
            d.normalize();
            const Vec3d dr = d.quatToRotationVector();
            errPos = dp.norm();
            errRot = dr.norm();
            if (errPos < 0.005 && errRot < 1e-5) break;

            Eigen::Matrix<double, 6, 6> J;
            Eigen::Matrix<double, 6, 1> e;
            for (unsigned i = 0; i < 6; i++) {
                const Vec3d v = cross(axis[i], T.getCenter() - origin[i]);
                for (unsigned k = 0; k < 3; k++) {
                    J(k, i) = v[k];
                    J(3 + k, i) = ROT_WEIGHT * axis[i][k];
                }
            }
            for (unsigned k = 0; k < 3; k++) {
                e(k) = dp[k];
                e(3 + k) = ROT_WEIGHT * dr[k];
            }
            const Eigen::Matrix<double, 6, 6> A = J * J.transpose() + DAMPING * DAMPING * Eigen::Matrix<double, 6, 6>::Identity();
            const Eigen::Matrix<double, 6, 1> dq = J.transpose() * A.ldlt().solve(e);
            for (unsigned i = 0; i < 6; i++) q[i] = std::clamp(q[i] + dq(i), qMin[i], qMax[i]);
        }
        return {errPos, errRot};
    }
};

inline constexpr double MAX_IK_STEP = 0.05;    // rad: change of the IK joints in one cycle, against a jump of configuration
inline constexpr double LIMIT_MARGIN = 0.05;   // rad: the IK stays this far from the joint limits

struct IkStep {
    bool reached;   // target reached by this step
    int atLimit;    // last joint on its limit, -1: none
};

// one cycle of the IK of the following: moves ikJoints towards the target
inline IkStep ikStep(const Ik & ik, const Pose & target, const JointLimits & limits, Joints & ikJoints) {
    // IK from the previous joints, inside the joint limits: when the target cannot be reached (joint
    // limit, out of reach, singularity), the robot goes as close as possible and keeps following the
    // rest of the motion; it is never blocked
    Joints qMin, qMax;
    for (unsigned i = 0; i < 6; i++) {
        // a joint already inside the margin is not pulled back, it only cannot go further
        qMin[i] = std::min(limits.minPosition[i] + LIMIT_MARGIN, ikJoints[i]);
        qMax[i] = std::max(limits.maxPosition[i] - LIMIT_MARGIN, ikJoints[i]);
    }
    Joints solution = ikJoints;
    const auto [errPos, errRot] = ik.solve(target, solution, qMin, qMax);

    // continuity: the IK joints change by at most MAX_IK_STEP in one cycle (no jump of configuration)
    double change = 0.0;
    for (unsigned i = 0; i < 6; i++) change = std::max(change, std::abs(solution[i] - ikJoints[i]));
    const double k = change > MAX_IK_STEP ? MAX_IK_STEP / change : 1.0;
    for (unsigned i = 0; i < 6; i++) ikJoints[i] += k * (solution[i] - ikJoints[i]);

    const bool reached = errPos < 0.5 && errRot < 0.5 * M_PI / 180.0 && k == 1.0;
    int atLimit = -1;
    for (unsigned i = 0; i < 6; i++)
        if (ikJoints[i] <= qMin[i] + 1e-3 || ikJoints[i] >= qMax[i] - 1e-3) atLimit = i;

    return {reached, atLimit};
}

// joint command following the IK joints: trapezoidal profile on each joint, limited in speed and acceleration
struct JointFollower {
    Joints command{}, speed{};

    void step(const Joints & target, const JointLimits & limits, double ratio) {
        for (unsigned i = 0; i < 6; i++) {
            const double vmax = ratio * limits.speed[i], dv = ratio * limits.acceleration[i] * PERIOD;
            const double error = target[i] - command[i];
            const double braking = dv * (std::sqrt(0.25 + 2.0 * std::abs(error) / (dv * PERIOD)) - 0.5);
            const double wanted = std::copysign(std::min(vmax, braking), error);
            speed[i] += std::clamp(wanted - speed[i], -dv, dv);
            const double step = speed[i] * PERIOD;
            if (std::abs(step) >= std::abs(error)) {
                command[i] = target[i];
                speed[i] = 0.0;
            } else {
                command[i] += step;
            }
        }
    }
};

// one cycle of the continuous following: trapezoidal profile on each axis, rotation limited in speed
struct Follower {
    Pose command;
    Vec3d speed;
    double rotSpeed = 0.0;

    void step(const Pose & target, double maxSpeed, double maxAcceleration, double maxRotSpeed) {
        const double dv = maxAcceleration * PERIOD;
        for (unsigned i = 0; i < 3; i++) {
            const double error = target.position[i] - command.position[i];
            // fastest speed from which the axis can still stop on the target, braking by dv at each cycle
            const double braking = dv * (std::sqrt(0.25 + 2.0 * std::abs(error) / (dv * PERIOD)) - 0.5);
            const double wanted = std::copysign(std::min(maxSpeed, braking), error);
            speed[i] += std::clamp(wanted - speed[i], -dv, dv);
            const double s = speed[i] * PERIOD;
            if (std::abs(s) >= std::abs(error)) {
                command.position[i] = target.position[i];
                speed[i] = 0.0;
            } else {
                command.position[i] += s;
            }
        }

        // rotation: same profile on the angle between the command and the target (acceleration: 2 x max speed)
        Quat diff = target.orientation * command.orientation.inverse();
        diff.normalize();
        Vec3d axisAngle = diff.quatToRotationVector();
        const double angle = axisAngle.norm();
        const double maxW = maxRotSpeed * M_PI / 180.0, dw = 2.0 * maxW * PERIOD;
        if (angle < 1e-9) {
            command.orientation = target.orientation;
            rotSpeed = 0.0;
            return;
        }
        const double braking = dw * (std::sqrt(0.25 + 2.0 * angle / (dw * PERIOD)) - 0.5);
        rotSpeed += std::clamp(std::min(maxW, braking) - rotSpeed, -dw, dw);
        const double a = rotSpeed * PERIOD;
        if (a >= angle) {
            command.orientation = target.orientation;
            rotSpeed = 0.0;
        } else {
            const Vec3d r = axisAngle * (a / angle);
            command.orientation = Quat::createFromRotationVector(r[0], r[1], r[2]) * command.orientation;
            command.orientation.normalize();
        }
    }
};

} // namespace assist::robot::ur
