#include <ros2_robot/mrv1a/MRV1A_driver.h>
#include <sofa/core/ObjectFactory.h>

namespace ros2::robot {

int MRV1A_driverClass = sofa::core::RegisterObject("MRV1A_driver")
.add<MRV1A_driver>();

}
