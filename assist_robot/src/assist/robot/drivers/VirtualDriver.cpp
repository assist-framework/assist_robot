#include <assist/robot/drivers/VirtualDriver.h>
#include <assist/core/ObjectFactory.h>

namespace assist::robot::driver {

int VirtualDriverClass = core::ObjectFactory::RegisterObject()
.add<VirtualDriver>(R"(* The `VirtualDriver` node provides a software-only robot driver that mirrors
     target joint or pose commands into current joint and end-effector pose outputs.
     It contains two local tasks: `joint_update` reacts to modifications of the
     target joint input and validates by copying targets to current joints and
     computing the forward kinematics; `pose_update` is prepared to respond to
     pose updates (original code preserved but commented). This virtual driver is
     useful for simulation, testing, or feeding downstream consumers with the
     robot state derived from commanded targets. )"
);

}
