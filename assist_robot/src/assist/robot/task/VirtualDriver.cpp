#include <assist/robot/task/VirtualDriver.h>
#include <assist/core/ObjectFactory.h>

namespace assist::robot {

	int VirtualDriverClass = core::RegisterObject("VirtualDriver")
			.add_task<VirtualDriver>();

}
