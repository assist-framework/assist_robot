#include <assist/robot/RobotViewer.h>
#include <assist/gl/visual/OpenglFactory.h>
#include <assist/core/ObjectFactory.h>

namespace assist::robot::meshes {

int robotViewerCLASS = assist::gl::OpenglFactory::RegisterGL()
.add<RobotViewer>();

}

