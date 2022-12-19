#include <ros2/robot/JointInterpolation.h>
#include <ros2/flow/ObjectFactory.h>

namespace ros2::robot {

	int JointInterpolationClass = flow::RegisterObject("JointInterpolation")
			.add<JointInterpolation>();

}
