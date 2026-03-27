#include <assist/robot/interpolation/JointInterpolation.h>
#include <assist/core/ObjectFactory.h>

namespace assist::robot::interpolation {

int JointInterpolationClass = core::ObjectFactory::RegisterObject()
.add<JointInterpolation>(R"(* The `JointInterpolation` component performs smooth interpolation between the current
     * and target joint configurations of a robotic manipulator. It computes incremental
     * joint displacements per scheduler tick, respecting joint limits, and optionally
     * scales the motion across all joints. The resulting interpolated joint positions
     * are output for downstream processing in the task graph.)"
);

}
