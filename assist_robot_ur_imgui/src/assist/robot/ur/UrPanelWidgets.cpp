#include <assist/robot/ur/UrRobotPanelWidget.h>
#include <assist/robot/ur/UrMovePanelWidget.h>
#include <assist/visual/widget/WidgetFactory.h>

namespace assist::robot::ur {

int UrPanelWidgetsClass = assist::visual::WidgetFactory::RegisterWidget()
.add<UrRobotPanelWidget>()
.add<UrMovePanelWidget>();

}
