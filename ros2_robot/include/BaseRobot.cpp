#include <BaseRobot.h>
#include <GL/glew.h>
#include <GL/gl.h>
#include <GL/glu.h>
#include <GL/glut.h>
#include <GL/freeglut_std.h>
#include <GL/freeglut_ext.h>

namespace robot {

void BaseRobot::draw() {
  double N[4][4];
  glMatrixMode(GL_MODELVIEW);

  glPushMatrix();

  m_meshes[0]->draw();

  for (unsigned i=1;i<m_meshes.size();i++) {

    m_meshes[i]->draw();
  }
}


}
