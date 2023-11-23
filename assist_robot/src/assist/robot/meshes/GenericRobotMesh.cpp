#include <assist/robot/meshes/GenericRobotMesh.h>
#include <assist/core/ObjectFactory.h>

namespace assist::robot::meshes {

int GenericMeshCollectionClass = core::RegisterObject("GenericMeshCollection")
.add_task<GenericRobotMesh>()
.add_task<ObjRobotMesh>();

}
