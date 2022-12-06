#include <ros2/robot/DirectModel.h>
#include <ros2/flow/ObjectFactory.h>

namespace ros2::robot {

	int DirectModelClass = flow::RegisterObject("DirectModel")
			.add<DirectModel>();

}
