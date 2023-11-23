#pragma once

#include <assist/core/model/Base.h>
#include <assist/core/model/TaskNode.h>
#include <assist/core/type/RigidTypes.h>
#include <assist/core/Context.h>
#include <assist/robot/RobotModel.h>
#include <assist/robot/meshes/RobotMesh.h>

namespace assist::robot {

class RobotDrawer : virtual public core::TaskNode {
public:

    core::DataLinkIn<RobotModel> d_input;
    core::DataLinkIn<RobotMeshCollection> d_meshes;

    RobotDrawer()
    : d_input(initLink(&d_input,"input","Input pose of robot"))
    , d_meshes(initLink(&d_meshes,"meshes","Input pose of robot"))
    {

    }

};


}
