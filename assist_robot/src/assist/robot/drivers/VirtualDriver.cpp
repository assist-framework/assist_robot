#include <assist/robot/drivers/VirtualDriver.h>
#include <assist/core/ObjectFactory.h>

namespace assist::robot::driver {

int VirtualDriverClass = core::RegisterObject("VirtualDriver")
.add_task<VirtualDriver>();

}
