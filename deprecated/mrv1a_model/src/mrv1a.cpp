#include <mrv1a.h>


#include <mesh0.h>
#include <mesh1.h>
#include <mesh2.h>
#include <mesh3.h>
#include <mesh4.h>
#include <mesh5.h>
#include <mesh6.h>

namespace robot {

const ModelMesh MRV1AModel::getMesh(int i) const {
      constexpr static const double * positions[7] = { MRV1AModel_Mesh0::position,
                                                       MRV1AModel_Mesh1::position,
                                                       MRV1AModel_Mesh2::position,
                                                       MRV1AModel_Mesh3::position,
                                                       MRV1AModel_Mesh4::position,
                                                       MRV1AModel_Mesh5::position,
                                                       MRV1AModel_Mesh6::position };

      constexpr static unsigned n_positions[7] = { MRV1AModel_Mesh0::npositions,
                                                   MRV1AModel_Mesh1::npositions,
                                                   MRV1AModel_Mesh2::npositions,
                                                   MRV1AModel_Mesh3::npositions,
                                                   MRV1AModel_Mesh4::npositions,
                                                   MRV1AModel_Mesh5::npositions,
                                                   MRV1AModel_Mesh6::npositions };

      constexpr static const unsigned * triangles[7] = { MRV1AModel_Mesh0::triangles,
                                                         MRV1AModel_Mesh1::triangles,
                                                         MRV1AModel_Mesh2::triangles,
                                                         MRV1AModel_Mesh3::triangles,
                                                         MRV1AModel_Mesh4::triangles,
                                                         MRV1AModel_Mesh5::triangles,
                                                         MRV1AModel_Mesh6::triangles };

      constexpr static unsigned n_triangles[7] = { MRV1AModel_Mesh0::ntriangles,
                                                   MRV1AModel_Mesh1::ntriangles,
                                                   MRV1AModel_Mesh2::ntriangles,
                                                   MRV1AModel_Mesh3::ntriangles,
                                                   MRV1AModel_Mesh4::ntriangles,
                                                   MRV1AModel_Mesh5::ntriangles,
                                                   MRV1AModel_Mesh6::ntriangles };

      return ModelMesh(n_positions[i],
                       positions[i],
                       n_triangles[i],
                       triangles[i]);
}

}
