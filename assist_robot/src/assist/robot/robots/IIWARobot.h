#pragma once

#include <cmath>
#include <assist/robot/RobotInterface.h>
#include <assist/robot/RobotModel.h>

namespace assist::robot {

struct IIWAModel {


    static constexpr unsigned size() { return 7; }

    static constexpr bool isModified() { return true; }


    static constexpr double getTheta(int i) {
        constexpr double Theta[7] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        return Theta[i];
    }

    static constexpr double getAlpha(int i) {
        constexpr double Alpha[7] =  {0, -M_PI/2,M_PI/2,M_PI/2,-M_PI/2,-M_PI/2,M_PI/2};
        return Alpha[i];
    }

    static constexpr double getOffset(int i) {
        constexpr double Offset[7] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        return Offset[i];
    }

    static constexpr double getLength(int i) {
        constexpr double Length[7] = {0.360, 0.0, 0.420, 0.0, 0.400, 0.0, 0.14};
        return Length[i];
    }

    static constexpr double getMinValues(int i) {
        constexpr double MinValues[7] = {-360.0 * M_PI / 180.0,
                                         -360.0 * M_PI / 180.0,
                                         -360.0 * M_PI / 180.0,
                                         -360.0 * M_PI / 180.0,
                                         -360.0 * M_PI / 180.0,
                                         -360.0 * M_PI / 180.0,
                                         -360.0 * M_PI / 180.0};

        return MinValues[i];
    }

    static constexpr double getMaxValues(int i) {
        constexpr double MaxValues[7] = {360.0 * M_PI / 180.0,
                                         360.0 * M_PI / 180.0,
                                         360.0 * M_PI / 180.0,
                                         360.0 * M_PI / 180.0,
                                         360.0 * M_PI / 180.0,
                                         360.0 * M_PI / 180.0,
                                         360.0 * M_PI / 180.0};

        return MaxValues[i];
    }


};

class IIWARobot : public TRobotInterface<IIWAModel>
{
public:
    IIWARobot()
	{
        this->m_configuration << 0,0,0,0,0,0,0;
    }


};


class IIWARobotModel : public TRobotModel<IIWAModel> {
public:

};

}

