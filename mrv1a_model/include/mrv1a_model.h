#pragma once

#include <RobotInterface.h>
#include <mrv1a_struct.h>

namespace robot {

class MRV1A : public Model {
public:

  double getTheta(int i) const override {
    return MRVA1Model_struct::Theta[i];
  }

  double getAlpha(int i) const override  {
    return MRVA1Model_struct::Alpha[i];
  }

  double getOffset(int i) const override  {
    return MRVA1Model_struct::Offset[i];
  }

  double getLength(int i) const override  {
    return MRVA1Model_struct::Length[i];
  }

  double getMinValues(int i) const override  {
    return MRVA1Model_struct::MinValues[i];
  }

  double getMaxValues(int i) const override  {
    return MRVA1Model_struct::MaxValues[i];
  }

  MODELSIZE getSize() const override  {
    return (MODELSIZE) MRVA1Model_struct::size;
  }

  unsigned getnmesh() const override  {
    return MRVA1Model_struct::nmesh;
  }

  const ModelMesh getMesh(int i) const override  {
    return ModelMesh(MRVA1Model_struct::n_positions[i],
                     MRVA1Model_struct::positions[i],
                     MRVA1Model_struct::n_triangles[i],
                     MRVA1Model_struct::triangles[i]);
  }

  static const Model * getModel() {
    static MRV1A theModel;
    return & theModel;
  }

private:
  MRV1A() {}
};

}
