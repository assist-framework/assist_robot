#include <ros2_robot/JointInterpolation.h>
#include <sofa/core/ObjectFactory.h>

namespace sofa::ros2_robot {

int JointInterpolationClass = core::RegisterObject("JointInterpolation")
.add<JointInterpolation<6> >()
.add<JointInterpolation<7> >();

}

