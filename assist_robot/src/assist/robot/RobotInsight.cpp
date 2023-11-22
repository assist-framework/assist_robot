#include <assist/robot/RobotInsight.h>
#include <assist/core/ObjectFactory.h>

namespace assist::robot {

	int RobotInsightClass = core::RegisterObject("RobotInsight")
			.add_task<RobotInsight>();

}
