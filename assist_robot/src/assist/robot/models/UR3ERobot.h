#pragma once

#include <cmath>
#include <assist/robot/RobotModel.h>

namespace assist::robot::models {

struct UR3EModel {


    static constexpr unsigned size() { return 6; }

    static constexpr bool isModified() { return false; }

    static constexpr double getTheta(int i) {
        constexpr double Theta[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        return Theta[i];
    }

    static constexpr double getAlpha(int i) {
        constexpr double Alpha[6] =  {M_PI/2, 0, 0, M_PI/2, -M_PI/2, 0};
        return Alpha[i];
    }

    static constexpr double getOffset(int i) {
        constexpr double Offset[6] = {151.85, 0, 0, 131.05, 85.35, 92.1};
        return Offset[i];
    }

    static constexpr double getLength(int i) {
        constexpr double Length[6] = {0.0, -243.55, -213.2, 0.0, 0.0, 0.0};
        return Length[i];
    }

    static constexpr double getMinValues(int i) {
        constexpr double MinValues[6] = {-360.0 * M_PI / 180.0,
                                         -360.0 * M_PI / 180.0,
                                         -360.0 * M_PI / 180.0,
                                         -360.0 * M_PI / 180.0,
                                         -360.0 * M_PI / 180.0,
                                         -360.0 * M_PI / 180.0};

        return MinValues[i];
    }

    static constexpr double getMaxValues(int i) {
        constexpr double MaxValues[6] = {360.0 * M_PI / 180.0,
                                         360.0 * M_PI / 180.0,
                                         360.0 * M_PI / 180.0,
                                         360.0 * M_PI / 180.0,
                                         360.0 * M_PI / 180.0,
                                         360.0 * M_PI / 180.0};

        return MaxValues[i];
    }


};

class UR3ERobotModel : public TRobotModel<UR3EModel> {
public:

};

}

