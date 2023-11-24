#include <assist/robot/RobotViewer.h>
#include <assist/gl/visual/VisualFactory.h>
#include <assist/core/ObjectFactory.h>

namespace assist::robot::meshes {

int robotViewerCLASS = assist::gl::VisualFactory::RegisterClass()
.add_gl<RobotDrawer,RobotViewer>();

}

