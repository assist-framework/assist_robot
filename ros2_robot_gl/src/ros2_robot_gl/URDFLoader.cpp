#include <ros2_robot_gl/URDFLoader.h>
#include <sofa/core/ObjectFactory.h>

namespace sofa::ros2_robot {

int URDFLoaderClass = core::RegisterObject("URDFLoader")
.add<URDFLoader>();

}

