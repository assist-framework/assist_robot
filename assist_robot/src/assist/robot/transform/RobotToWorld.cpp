#include <assist/robot/transform/RobotToWorld.h>
#include <assist/core/ObjectFactory.h>

namespace assist::robot::transform {

int RobotToWorldClass = assist::core::ObjectFactory::RegisterObject()
.add<RobotToWorld >  (R"(* The `RobotToWorld` component transforms a position from the robot's local frame
     * to the world coordinate frame using a given robot-to-world transformation.
     * It takes the position in robot coordinates and the robot transform as inputs,
     * computes the world position, and outputs it for downstream tasks in the graph.)"
);

}
