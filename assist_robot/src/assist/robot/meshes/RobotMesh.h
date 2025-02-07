#pragma once

#include <assist/core/model/Base.h>
#include <assist/core/model/nodes/TaskNode.h>
#include <assist/robot/ToolBox.h>
#include <assist/core/model/TaskPolicy.h>

namespace assist::robot::meshes {

class RobotMeshCollection {
public:

    virtual unsigned size() const = 0;

    virtual unsigned getNbPositions(unsigned i) const = 0;

    virtual const  double * getPositions(unsigned i) const = 0;

    virtual unsigned getNbTriangles(unsigned i) const = 0;

    virtual const  unsigned * getTriangles(unsigned i) const = 0;

    friend inline std::istream& operator >> ( std::istream& in, RobotMeshCollection & )
    { return in; }

    friend inline std::ostream& operator << (std::ostream& out, const RobotMeshCollection & )
    { return out; }

};


}
