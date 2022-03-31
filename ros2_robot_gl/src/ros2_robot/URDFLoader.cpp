#include <ros2_robot/URDFLoader.h>
#include <ros2/flow/ObjectFactory.h>

namespace ros2::robot::gl {

int URDFLoaderClass = flow::RegisterObject("URDFLoader")
.add<URDFLoader>();

}

