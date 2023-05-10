#include <assist/robot/task/RobotInsight.h>
#include <assist/core/ObjectFactory.h>

namespace assist::robot {

	int RobotInsightClass = core::RegisterObject("RobotInsight")
			.add_task<RobotInsight>();

}
