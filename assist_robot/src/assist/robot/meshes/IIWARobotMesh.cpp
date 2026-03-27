#include <assist/robot/meshes/IIWARobotMesh.h>
#include <assist/core/ObjectFactory.h>
#include <assist/robot/meshes/IIWA/mesh0.h>
#include <assist/robot/meshes/IIWA/mesh1.h>
#include <assist/robot/meshes/IIWA/mesh2.h>
#include <assist/robot/meshes/IIWA/mesh3.h>
#include <assist/robot/meshes/IIWA/mesh4.h>
#include <assist/robot/meshes/IIWA/mesh5.h>
#include <assist/robot/meshes/IIWA/mesh6.h>
#include <assist/robot/meshes/IIWA/mesh7.h>

namespace assist::robot::meshes {

static unsigned npos [8] = {
    IIWAModel_Mesh0::npositions,
    IIWAModel_Mesh1::npositions,
    IIWAModel_Mesh2::npositions,
    IIWAModel_Mesh3::npositions,
    IIWAModel_Mesh4::npositions,
    IIWAModel_Mesh5::npositions,
    IIWAModel_Mesh6::npositions,
    IIWAModel_Mesh7::npositions
};

static const double * pos [8] = {
    IIWAModel_Mesh0::position,
    IIWAModel_Mesh1::position,
    IIWAModel_Mesh2::position,
    IIWAModel_Mesh3::position,
    IIWAModel_Mesh4::position,
    IIWAModel_Mesh5::position,
    IIWAModel_Mesh6::position,
    IIWAModel_Mesh7::position
};

static unsigned ntri [8] = {
    IIWAModel_Mesh0::ntriangles,
    IIWAModel_Mesh1::ntriangles,
    IIWAModel_Mesh2::ntriangles,
    IIWAModel_Mesh3::ntriangles,
    IIWAModel_Mesh4::ntriangles,
    IIWAModel_Mesh5::ntriangles,
    IIWAModel_Mesh6::ntriangles,
    IIWAModel_Mesh7::ntriangles
};

static const unsigned * tri [8] = {
    IIWAModel_Mesh0::triangles,
    IIWAModel_Mesh1::triangles,
    IIWAModel_Mesh2::triangles,
    IIWAModel_Mesh3::triangles,
    IIWAModel_Mesh4::triangles,
    IIWAModel_Mesh5::triangles,
    IIWAModel_Mesh6::triangles,
    IIWAModel_Mesh7::triangles
};

unsigned IIWARobotMesh::size() const { return 8; }

unsigned IIWARobotMesh::getNbPositions(unsigned i) const { return npos[i]; }

const double * IIWARobotMesh::getPositions(unsigned i) const { return pos[i]; }

unsigned IIWARobotMesh::getNbTriangles(unsigned i) const { return ntri[i]; }

const unsigned * IIWARobotMesh::getTriangles(unsigned i) const { return tri[i]; }

int IIWARobotMeshClass = core::ObjectFactory::RegisterData()
.add<IIWARobotMesh>(R"(* `IIWARobotMesh` provides access to the geometric mesh of the IIWA robot.
     * It exposes the number of meshes, vertex positions, and triangle indices
     * for each mesh, allowing for visualization, collision checking, and
     * simulation purposes.)");

}
