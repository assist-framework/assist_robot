#pragma once

#include <assist/core/model/Base.h>
#include <assist/core/model/TaskNode.h>
#include <assist/core/type/RigidTypes.h>
#include <assist/core/Context.h>
#include <assist/robot/data/RobotInterface.h>

namespace assist::robot {

template<class ROBOT>
class RobotDrawer : virtual public core::TaskNode
{
public:

    core::DataLinkIn<ROBOT> d_input;

    RobotDrawer()
            : d_input(initLink(&d_input,"input","Input pose of the camera"))
    {}


    virtual ~RobotDrawer() = default;

    virtual bool isDataAvail()
    {
        return d_input.isConnectedToData();
    }

    virtual const ROBOT& getData()
    {
        return d_input.getValue();
    }
};


}
