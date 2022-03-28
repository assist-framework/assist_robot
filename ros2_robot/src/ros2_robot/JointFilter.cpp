#include <ros2_robot/JointFilter.h>
#include <sofa/core/ObjectFactory.h>

namespace sofa::robot {

int JointFilterClass = core::RegisterObject("JointFilter")
.add<JointFilter<6> >()
.add<JointFilter<7> >();

}

