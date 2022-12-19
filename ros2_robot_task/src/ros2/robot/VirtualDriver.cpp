#include <ros2/robot/VirtualDriver.h>
#include <ros2/flow/ObjectFactory.h>

namespace ros2::robot {

	int VirtualDriverClass = flow::RegisterObject("VirtualDriver")
			.add<VirtualDriver>();

}
