#pragma once

#include <math.h>

#include <assist/robot/meshes/IIWA/mesh0.h>
#include <assist/robot/meshes/IIWA/mesh1.h>
#include <assist/robot/meshes/IIWA/mesh2.h>
#include <assist/robot/meshes/IIWA/mesh3.h>
#include <assist/robot/meshes/IIWA/mesh4.h>
#include <assist/robot/meshes/IIWA/mesh5.h>
#include <assist/robot/meshes/IIWA/mesh6.h>
#include <assist/robot/meshes/IIWA/mesh7.h>

namespace assist::robot {


struct IIWAMeshes {

    constexpr unsigned size() { return 8; }

    static constexpr const double * getMeshPositions(int i) {
          constexpr const double * positions[8] = { IIWAModel_Mesh0::position,
                                                    IIWAModel_Mesh1::position,
                                                    IIWAModel_Mesh2::position,
                                                    IIWAModel_Mesh3::position,
                                                    IIWAModel_Mesh4::position,
                                                    IIWAModel_Mesh5::position,
                                                    IIWAModel_Mesh6::position,
                                                    IIWAModel_Mesh7::position};
          return positions[i];
    }

    static constexpr unsigned getMeshPositionSize(int i) {
          constexpr unsigned n_positions[8] = { IIWAModel_Mesh0::npositions,
                                                IIWAModel_Mesh1::npositions,
                                                IIWAModel_Mesh2::npositions,
                                                IIWAModel_Mesh3::npositions,
                                                IIWAModel_Mesh4::npositions,
                                                IIWAModel_Mesh5::npositions,
                                                IIWAModel_Mesh6::npositions,
                                                IIWAModel_Mesh7::npositions};
          return n_positions[i];
    }

    static constexpr const unsigned * getMeshTriangles(int i) {
          constexpr const unsigned * triangles[8] = { IIWAModel_Mesh0::triangles,
                                                      IIWAModel_Mesh1::triangles,
                                                      IIWAModel_Mesh2::triangles,
                                                      IIWAModel_Mesh3::triangles,
                                                      IIWAModel_Mesh4::triangles,
                                                      IIWAModel_Mesh5::triangles,
                                                      IIWAModel_Mesh6::triangles,
                                                      IIWAModel_Mesh7::triangles};

          return triangles[i];
    }

    static constexpr unsigned getMeshTriangleSize(int i) {
          constexpr unsigned n_triangles[8] = { IIWAModel_Mesh0::ntriangles,
                                                IIWAModel_Mesh1::ntriangles,
                                                IIWAModel_Mesh2::ntriangles,
                                                IIWAModel_Mesh3::ntriangles,
                                                IIWAModel_Mesh4::ntriangles,
                                                IIWAModel_Mesh5::ntriangles,
                                                IIWAModel_Mesh6::ntriangles,
                                                IIWAModel_Mesh7::ntriangles};

          return n_triangles[i];
    }

};

}
