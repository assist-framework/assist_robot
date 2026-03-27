#include <assist/robot/interpolation/TrajectoryInterpolation.h>
#include <assist/core/ObjectFactory.h>

namespace assist::robot::interpolation {

int TrajectoryInterpolationClass = core::ObjectFactory::RegisterObject()
.add<TrajectoryInterpolation>(R"(* The `TrajectoryInterpolation` task iterates through a provided trajectory (a vector of Rigid3d poses)
     * and outputs an interpolated/current pose at each scheduler tick. It supports an optional
     * back-and-forth mode that reverses traversal at the ends of the trajectory. The node requires
     * the trajectory input and the interpolated pose output to be connected and reacts to scheduler
     * signals and task validation events. )");

}
