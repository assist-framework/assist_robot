#include <assist/robot/meshes/UR3ERobotMesh.h>
#include <assist/core/ObjectFactory.h>
#include <assist/robot/meshes/UR3E/mesh0.h>
#include <assist/robot/meshes/UR3E/mesh1.h>
#include <assist/robot/meshes/UR3E/mesh2.h>
#include <assist/robot/meshes/UR3E/mesh3.h>
#include <assist/robot/meshes/UR3E/mesh4.h>
#include <assist/robot/meshes/UR3E/mesh5.h>
#include <assist/robot/meshes/UR3E/mesh6.h>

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

unsigned UR3ERobotMesh::size() const { return 7; }

unsigned UR3ERobotMesh::getNbPositions(unsigned i) const { return npos[i]; }

const double * UR3ERobotMesh::getPositions(unsigned i) const { return pos[i]; }

unsigned UR3ERobotMesh::getNbTriangles(unsigned i) const { return ntri[i]; }

const unsigned * UR3ERobotMesh::getTriangles(unsigned i) const { return tri[i]; }

int UR3ERobotMeshClass = core::ObjectFactory::RegisterData()
.add<UR3ERobotMesh>(R"(* `UR3ERobotMesh` provides access to the geometric mesh of the UR3E robot.
     * It exposes the number of meshes, vertex positions, and triangle indices
     * for each mesh, enabling visualization, collision checking, or simulation
     * tasks.)"






);

}
