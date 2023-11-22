#pragma once

#include <assist/core/model/Base.h>
#include <assist/core/model/TaskNode.h>
#include <assist/core/type/RigidTypes.h>
#include <assist/core/Context.h>
#include <assist/robot/RobotInterface.h>

namespace assist::robot {

template<class ROBOT,class MODEL_MESH>
class RobotDrawer : virtual public core::TaskNode
{
public:

    core::DataLinkIn<ROBOT> d_input;
//    core::DataLinkIn<ROBOT> d_input;

    RobotDrawer()
    : d_input(initLink(&d_input,"input","Input pose of robot")) {

    }


    virtual ~RobotDrawer() = default;

    virtual bool isDataAvail()
    {
        return d_input.isConnected();
    }

    virtual const ROBOT& getData()
    {
        return d_input.getValue();
    }

private:

};


}
