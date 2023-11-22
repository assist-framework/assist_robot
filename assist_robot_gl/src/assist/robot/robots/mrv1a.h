#pragma once


#include <assist/robot/meshes/MRV1A/mesh0.h>
#include <assist/robot/meshes/MRV1A/mesh1.h>
#include <assist/robot/meshes/MRV1A/mesh2.h>
#include <assist/robot/meshes/MRV1A/mesh3.h>
#include <assist/robot/meshes/MRV1A/mesh4.h>
#include <assist/robot/meshes/MRV1A/mesh5.h>
#include <assist/robot/meshes/MRV1A/mesh6.h>

#include <cmath>

namespace assist::robot {

struct MRVA1ModelMesh {

    constexpr unsigned size() { return 7; }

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

	static const double * getMeshPositions(int meshId)
	{
		return positions[meshId];
	}


    static unsigned getMeshPositionSize(int meshId)
	{
		return n_positions[meshId];
	}

	static const unsigned * getMeshTriangles(int meshId)
	{
		return triangles[meshId];
	}

    static unsigned  getMeshTriangleSize(int meshId)
	{
		return n_triangles[meshId];
	}
};

}
