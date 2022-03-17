#pragma once

#include <math.h>
#include <ros2_robot/mrv1a/mesh0.h>
#include <ros2_robot/mrv1a/mesh1.h>
#include <ros2_robot/mrv1a/mesh2.h>
#include <ros2_robot/mrv1a/mesh3.h>
#include <ros2_robot/mrv1a/mesh4.h>
#include <ros2_robot/mrv1a/mesh5.h>
#include <ros2_robot/mrv1a/mesh6.h>
#include <ros2_robot/RobotModel.h>

namespace ros2::robot {

class MRV1AModel {
public:
    static constexpr unsigned size() { return 6; }

    static constexpr bool isModified() { return true; }

    static constexpr double getTheta(int i) {
      constexpr double Theta[6] = {0.0, -M_PI / 2, M_PI / 2, 0.0, 0.0, 0.0};
      return Theta[i];
    }

    static constexpr double getAlpha(int i) {
      constexpr double Alpha[6] = {-M_PI / 2, 0.0, M_PI / 2, -M_PI / 2, M_PI / 2, 0.0};
      return Alpha[i];
    }

    static constexpr double getOffset(int i) {
      constexpr double Offset[6] = {300.0, 0.0, 0.0, 160.0, 0.0, 72.0};
      return Offset[i];
    }

    static constexpr double getLength(int i) {
      constexpr double Length[6] = {0.0, 250.0, -90.0, 0.0, 0.0, 0.0};
      return Length[i];
    }

    static constexpr double getMinValues(int i) {
      constexpr double MinValues[6] = {-150.0 * M_PI / 180.0, -42.0 * M_PI / 180.0, 60.0 * M_PI / 180.0,
                                     -160.0 * M_PI / 180.0, -90.0 * M_PI / 180.0, -200.0 * M_PI / 180.0};

      return MinValues[i];
    }

    static constexpr double getMaxValues(int i) {
      constexpr double MaxValues[6] = {150.0 * M_PI / 180.0, 80.0 * M_PI / 180.0, 155.0 * M_PI / 180.0,
                                     160.0 * M_PI / 180.0, 90.0 * M_PI / 180.0, 200.0 * M_PI / 180.0};

      return MaxValues[i];
    }

    static constexpr const double * getMeshPositions(int i) {
          constexpr const double * positions[7] = { MRV1AModel_Mesh0::position,
                                                    MRV1AModel_Mesh1::position,
                                                    MRV1AModel_Mesh2::position,
                                                    MRV1AModel_Mesh3::position,
                                                    MRV1AModel_Mesh4::position,
                                                    MRV1AModel_Mesh5::position,
                                                    MRV1AModel_Mesh6::position };
          return positions[i];
    }

    static constexpr unsigned getMeshPositionSize(int i) {
          constexpr unsigned n_positions[7] = { MRV1AModel_Mesh0::npositions,
                                                MRV1AModel_Mesh1::npositions,
                                                MRV1AModel_Mesh2::npositions,
                                                MRV1AModel_Mesh3::npositions,
                                                MRV1AModel_Mesh4::npositions,
                                                MRV1AModel_Mesh5::npositions,
                                                MRV1AModel_Mesh6::npositions };
          return n_positions[i];
    }

    static constexpr const unsigned * getMeshTriangles(int i) {
          constexpr const unsigned * triangles[7] = { MRV1AModel_Mesh0::triangles,
                                                      MRV1AModel_Mesh1::triangles,
                                                      MRV1AModel_Mesh2::triangles,
                                                      MRV1AModel_Mesh3::triangles,
                                                      MRV1AModel_Mesh4::triangles,
                                                      MRV1AModel_Mesh5::triangles,
                                                      MRV1AModel_Mesh6::triangles };

          return triangles[i];
    }

    static constexpr unsigned getMeshTriangleSize(int i) {
          constexpr unsigned n_triangles[7] = { MRV1AModel_Mesh0::ntriangles,
                                                MRV1AModel_Mesh1::ntriangles,
                                                MRV1AModel_Mesh2::ntriangles,
                                                MRV1AModel_Mesh3::ntriangles,
                                                MRV1AModel_Mesh4::ntriangles,
                                                MRV1AModel_Mesh5::ntriangles,
                                                MRV1AModel_Mesh6::ntriangles };

          return n_triangles[i];
    }

};

}
