#pragma once

#include <math.h>
#include <RobotModel.h>

namespace robot {

class MRV1AModel : public Model {
public:
    unsigned getSize() const override {
      return 6;
    }

    bool isModified() const override {
        return true;
    }

    double getTheta(int i) const override {
      constexpr static double Theta[6] = {0.0, -M_PI / 2, M_PI / 2, 0.0, 0.0, 0.0};
      return Theta[i];
    }

    double getAlpha(int i) const override  {
      constexpr static double Alpha[6] = {-M_PI / 2, 0.0, M_PI / 2, -M_PI / 2, M_PI / 2, 0.0};
      return Alpha[i];
    }

    double getOffset(int i) const override  {
      constexpr static double Offset[6] = {300.0, 0.0, 0.0, 160.0, 0.0, 72.0};
      return Offset[i];
    }

    double getLength(int i) const override  {
      constexpr static double Length[6] = {0.0, 250.0, -90.0, 0.0, 0.0, 0.0};
      return Length[i];
    }

    double getMinValues(int i) const override  {
      constexpr static double MinValues[6] = {-150.0 * M_PI / 180.0, -42.0 * M_PI / 180.0, 60.0 * M_PI / 180.0,
                                     -160.0 * M_PI / 180.0, -90.0 * M_PI / 180.0, -200.0 * M_PI / 180.0};

      return MinValues[i];
    }

    double getMaxValues(int i) const override  {
      constexpr static double MaxValues[6] = {150.0 * M_PI / 180.0, 80.0 * M_PI / 180.0, 155.0 * M_PI / 180.0,
                                     160.0 * M_PI / 180.0, 90.0 * M_PI / 180.0, 200.0 * M_PI / 180.0};

      return MaxValues[i];
    }

    const ModelMesh getMesh(int i) const override;

    static const Model * getModel() {
        static MRV1AModel theModel;
        return &theModel;
    }

private:
    MRV1AModel() {}
};

}
