#include <assist/robot/meshes/GenericRobotMesh.h>
#include <assist/core/ObjectFactory.h>

namespace assist::robot::meshes {

int GenericMeshCollectionClass = core::ObjectFactory::RegisterObject()
.add<GenericRobotMesh>(R"(* The `GenericRobotMesh` component manages a collection of robot meshes associated
     * with a robot model. It exposes the meshes through the `RobotListMeshCollection`
     * interface, allowing downstream components to query mesh geometry, including
     * vertex positions and triangle indices. This enables tasks such as visualization,
     * collision detection, or other geometric computations based on the robot's mesh
     * data. The component ensures that all meshes are valid and associated with the
     * connected robot model before exposing them.)")
.add<ObjRobotMesh>(R"(* The `ObjRobotMesh` component represents a single robot mesh loaded from an external
     * file. It provides access to the mesh through the `ObjRobotMeshData` interface,
     * allowing queries for mesh index, vertex positions, and triangle indices (though
     * currently placeholders return empty data). The component exposes parameters for
     * the mesh ID and filename, and automatically triggers reload or update events
     * when these parameters change, enabling dynamic integration into the task graph.)");

}
