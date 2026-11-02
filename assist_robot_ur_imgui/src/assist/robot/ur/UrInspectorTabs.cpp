#include <assist/robot/ur/UrRobot.h>
#include <assist/robot/ur/UrRobotTab.h>
#include <assist/robot/ur/UrMotionTab.h>
#include <assist/visual/inspector/InspectorTabs.h>

namespace assist::robot::ur {

// tabs Robot and Motion of a selected UrRobot, in the inspectors of the node editor and of the 3D view
namespace {

UrRobot * selectedRobot(const visual::InspectorContext & context) { return dynamic_cast<UrRobot *>(context.model); }

bool isRobot(const visual::InspectorContext & context) { return selectedRobot(context) != nullptr; }

void drawRobot(const visual::InspectorContext & context) {
    if (UrRobot * robot = selectedRobot(context)) UrRobotTab::draw(robot->robotShared());
}

void drawMotion(const visual::InspectorContext & context) {
    if (UrRobot * robot = selectedRobot(context)) UrMotionTab::draw(robot->motionShared());
}

int registration = [] {
    for (const char * view : {"node-editor", "opengl"}) {
        visual::register_inspector_tab(view, "Robot", &isRobot, &drawRobot);
        visual::register_inspector_tab(view, "Motion", &isRobot, &drawMotion);
    }
    return 0;
}();

}

}
