#include <ros2_robot/URDFLoader.h>
#include <sofa/core/ObjectFactory.h>

namespace sofa::ros2_robot {

SOFA_DECL_CLASS(URDFLoader)

int URDFLoaderClass = core::RegisterObject("URDFLoader")
.add<URDFLoader>();

}

