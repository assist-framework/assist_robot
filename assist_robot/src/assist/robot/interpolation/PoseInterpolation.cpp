#include <assist/robot/interpolation/PoseInterpolation.h>
#include <assist/core/ObjectFactory.h>

namespace assist::robot::interpolation {

int PoseInterpolationClass = core::RegisterObject("PoseInterpolation")
.add_task<PoseInterpolation>();

}
