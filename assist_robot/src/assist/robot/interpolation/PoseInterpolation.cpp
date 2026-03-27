#include <assist/robot/interpolation/PoseInterpolation.h>
#include <assist/core/ObjectFactory.h>

namespace assist::robot::interpolation {

int PoseInterpolationClass = core::ObjectFactory::RegisterObject()
.add<PoseInterpolation>(R"(* The `PoseInterpolation` node smoothly interpolates between the robot’s current pose and a target pose.
   * It computes linear and angular velocities based on user-defined meters/second and radians/second rates,
   * producing intermediate poses at each scheduler tick. This ensures smooth, time-based motion toward the
   * target pose, with consistent speed control for both translation and rotation.)");

}
