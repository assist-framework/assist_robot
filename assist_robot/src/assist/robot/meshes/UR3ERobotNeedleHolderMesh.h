#pragma once

#include <assist/core/model/Base.h>
#include <assist/core/model/nodes/TaskNode.h>
#include <assist/robot/ToolBox.h>
#include <assist/core/model/TaskPolicy.h>
#include <assist/robot/meshes/RobotMesh.h>
#include <assist/robot/RobotModel.h>
#include <assist/robot/meshes/RobotMesh.h>

namespace assist::robot::meshes {

class UR3ERobotNeedleHolderMesh : public RobotMeshCollection {
public:

    unsigned size() const override;

    unsigned getNbPositions(unsigned i) const override;

    const  double * getPositions(unsigned i) const override;

    unsigned getNbTriangles(unsigned i) const override;

    const  unsigned * getTriangles(unsigned i) const override;


};

}
