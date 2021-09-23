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
//    glColor3f(0.5 + 0.5/(double)i , 0.5 + 0.5/(double)i, 0.5 + 0.0/(double)i);
    glColor3f(1.0,1.0,1.0);

    Rigid M1 = getLinkTransformation(i - 1, m_actualJoints[i - 1]);
    M1.writeOpenGlMatrix((double*)N);

    glMultMatrixd((double*)N);

    m_meshes[i]->draw();
  }

  glPopMatrix();
}


}
