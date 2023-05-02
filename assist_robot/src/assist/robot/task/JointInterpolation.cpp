#include <assist/robot/task/JointInterpolation.h>
#include <assist/core/ObjectFactory.h>

namespace assist::robot {

	int JointInterpolationClass = core::RegisterObject("JointInterpolation")
			.add_task<JointInterpolation>();

}
