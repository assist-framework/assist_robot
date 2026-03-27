#include <assist/robot/meshes/UR3ERobotNeedleHolderMesh.h>
#include <assist/core/ObjectFactory.h>
#include <assist/robot/meshes/UR3E/mesh0.h>
#include <assist/robot/meshes/UR3E/mesh1.h>
#include <assist/robot/meshes/UR3E/mesh2.h>
#include <assist/robot/meshes/UR3E/mesh3.h>
#include <assist/robot/meshes/UR3E/mesh4.h>
#include <assist/robot/meshes/UR3E/mesh5.h>
#include <assist/robot/meshes/UR3E/mesh6_NeedleHolder.h>

namespace assist::robot::meshes {

static unsigned npos [7] = {
    UR3EModel_Mesh0::npositions,
    UR3EModel_Mesh1::npositions,
    UR3EModel_Mesh2::npositions,
    UR3EModel_Mesh3::npositions,
    UR3EModel_Mesh4::npositions,
    UR3EModel_Mesh5::npositions,
    UR3EModel_Mesh6::npositions
};

static const double * pos [7] = {
    UR3EModel_Mesh0::position,
    UR3EModel_Mesh1::position,
    UR3EModel_Mesh2::position,
    UR3EModel_Mesh3::position,
    UR3EModel_Mesh4::position,
    UR3EModel_Mesh5::position,
    UR3EModel_Mesh6::position
};

static unsigned ntri [7] = {
    UR3EModel_Mesh0::ntriangles,
    UR3EModel_Mesh1::ntriangles,
    UR3EModel_Mesh2::ntriangles,
    UR3EModel_Mesh3::ntriangles,
    UR3EModel_Mesh4::ntriangles,
    UR3EModel_Mesh5::ntriangles,
    UR3EModel_Mesh6::ntriangles
};

static const unsigned * tri [7] = {
    UR3EModel_Mesh0::triangles,
    UR3EModel_Mesh1::triangles,
    UR3EModel_Mesh2::triangles,
    UR3EModel_Mesh3::triangles,
    UR3EModel_Mesh4::triangles,
    UR3EModel_Mesh5::triangles,
    UR3EModel_Mesh6::triangles
};

unsigned UR3ERobotNeedleHolderMesh::size() const { return 7; }

unsigned UR3ERobotNeedleHolderMesh::getNbPositions(unsigned i) const { return npos[i]; }

const double * UR3ERobotNeedleHolderMesh::getPositions(unsigned i) const { return pos[i]; }

unsigned UR3ERobotNeedleHolderMesh::getNbTriangles(unsigned i) const { return ntri[i]; }

const unsigned * UR3ERobotNeedleHolderMesh::getTriangles(unsigned i) const { return tri[i]; }

int UR3ERobotNeedleHolderMeshClass = core::ObjectFactory::RegisterData()
.add<UR3ERobotNeedleHolderMesh>(R"(* `UR3ERobotNeedleHolderMesh` provides the 3D mesh of the UR3E's
     * needle holder. Implements `RobotMeshCollection` to access
     * vertex positions, triangle indices, and mesh count for
     * visualization and simulation.)");

}
