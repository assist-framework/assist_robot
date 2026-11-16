#pragma once

#include <assist/robot/RobotModel.h>

#include <limits>

namespace assist::robot::models {

/**
 * Six degree-of-freedom rigid pose model kept for the historical RigidRobot
 * scenes.  The first three coordinates are the translation and the last three
 * are XYZ Euler angles, exactly as in the former TRobotInterface model.
 */
class RigidRobot : public InversibleRobot {
public:
    unsigned size() const override { return 6; }

    Rigid directModel(const RobotJoints& joints) const override {
        if (joints.size() != 6) return Rigid();
        return Rigid(
            Vec3d(joints[0], joints[1], joints[2]),
            Quat::fromEuler(joints[3], joints[4], joints[5]));
    }

    bool inverseModel(const Rigid& pose, RobotJoints& joints) const override {
        const Vec3d euler = pose.getOrientation().toEulerVector();
        joints.resize(6);
        joints[0] = pose.getCenter()[0];
        joints[1] = pose.getCenter()[1];
        joints[2] = pose.getCenter()[2];
        joints[3] = euler[0];
        joints[4] = euler[1];
        joints[5] = euler[2];
        return true;
    }

    Rigid getLinkTransformation(unsigned, double) const override {
        return Rigid();
    }

    std::tuple<double, double> getJointLimit(int) const override {
        return {
            -std::numeric_limits<double>::infinity(),
            std::numeric_limits<double>::infinity()
        };
    }
};

} // namespace assist::robot::models
