#pragma once

#include <assist/core/model/Base.h>
#include <assist/core/model/TaskNode.h>
#include <assist/robot/ToolBox.h>
#include <assist/core/model/TaskPolicy.h>


namespace assist::robot {

class RobotMesh {
public:

};

class BaseRobotMeshCollection {
public:


};

class RobotMeshCollection : public BaseRobotMeshCollection, public core::TaskNode {
public:

    core::DataListInput<RobotMesh> d_robot;

    RobotMeshCollection()
    : d_robot(initLink(&d_robot,"meshes", "2D image output")) {

    }

};


}
