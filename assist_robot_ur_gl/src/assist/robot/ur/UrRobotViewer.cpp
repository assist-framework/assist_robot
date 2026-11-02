#include <assist/robot/ur/UrRobotViewer.h>
#include <assist/gl/visual/OpenglFactory.h>

namespace assist::robot::ur {

int visual_UrRobot = assist::gl::OpenglFactory::RegisterGL()
.add<UrRobotViewer>();

}
