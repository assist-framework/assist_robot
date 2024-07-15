#include <assist/robot/RobotModel.h>
#include <assist/robot/RobotWidget.h>
#include <assist/visual/widget/WidgetFactory.h>

namespace assist::robot {

int robotWidgetCLASS = assist::visual::WidgetFactory::RegisterClass()
.add_widget<RobotTransform,RobotTransformWidget>()
.add_widget<RobotJoints,RobotJointsWidget>();

}

