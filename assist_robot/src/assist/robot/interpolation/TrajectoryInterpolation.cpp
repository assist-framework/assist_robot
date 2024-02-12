#include <assist/robot/interpolation/TrajectoryInterpolation.h>
#include <assist/core/ObjectFactory.h>

namespace assist::robot::interpolation {

int TrajectoryInterpolationClass = core::RegisterObject("TrajectoryInterpolation")
.add_task<TrajectoryInterpolation>();

}
