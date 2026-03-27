#include <assist/robot/meshes/MRV1ARobotMesh.h>
#include <assist/core/ObjectFactory.h>
#include <assist/robot/meshes/MRV1A/mesh0.h>
#include <assist/robot/meshes/MRV1A/mesh1.h>
#include <assist/robot/meshes/MRV1A/mesh2.h>
#include <assist/robot/meshes/MRV1A/mesh3.h>
#include <assist/robot/meshes/MRV1A/mesh4.h>
#include <assist/robot/meshes/MRV1A/mesh5.h>
#include <assist/robot/meshes/MRV1A/mesh6.h>

namespace assist::robot::meshes {

static unsigned npos [7] = {
    MRV1AModel_Mesh0::npositions,
    MRV1AModel_Mesh1::npositions,
    MRV1AModel_Mesh2::npositions,
    MRV1AModel_Mesh3::npositions,
    MRV1AModel_Mesh4::npositions,
    MRV1AModel_Mesh5::npositions,
    MRV1AModel_Mesh6::npositions
};

static const double * pos [7] = {
    MRV1AModel_Mesh0::position,
    MRV1AModel_Mesh1::position,
    MRV1AModel_Mesh2::position,
    MRV1AModel_Mesh3::position,
    MRV1AModel_Mesh4::position,
    MRV1AModel_Mesh5::position,
    MRV1AModel_Mesh6::position
};

static unsigned ntri [7] = {
    MRV1AModel_Mesh0::ntriangles,
    MRV1AModel_Mesh1::ntriangles,
    MRV1AModel_Mesh2::ntriangles,
    MRV1AModel_Mesh3::ntriangles,
    MRV1AModel_Mesh4::ntriangles,
    MRV1AModel_Mesh5::ntriangles,
    MRV1AModel_Mesh6::ntriangles
};

static const unsigned * tri [7] = {
    MRV1AModel_Mesh0::triangles,
    MRV1AModel_Mesh1::triangles,
    MRV1AModel_Mesh2::triangles,
    MRV1AModel_Mesh3::triangles,
    MRV1AModel_Mesh4::triangles,
    MRV1AModel_Mesh5::triangles,
    MRV1AModel_Mesh6::triangles
};

unsigned MRV1ARobotMesh::size() const { return 7; }

unsigned MRV1ARobotMesh::getNbPositions(unsigned i) const { return npos[i]; }

const double * MRV1ARobotMesh::getPositions(unsigned i) const { return pos[i]; }

unsigned MRV1ARobotMesh::getNbTriangles(unsigned i) const { return ntri[i]; }

const unsigned * MRV1ARobotMesh::getTriangles(unsigned i) const { return tri[i]; }

int MRV1ARobotMeshClass = core::ObjectFactory::RegisterData()
.add<MRV1ARobotMesh>(R"(* `MRV1ARobotMesh` provides the 3D mesh data of the MRV1A robot,
     * implementing `RobotMeshCollection` to access vertex positions,
     * triangle indices, and the number of meshes for visualization
     * or simulation purposes.)");

}
