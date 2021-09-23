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


};

}
