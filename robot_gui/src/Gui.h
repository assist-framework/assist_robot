#pragma once

#include <unistd.h>
#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <GL/glew.h>
#include <GL/gl.h>
#include <GL/glu.h>
#include <GL/glut.h>
#include <GL/freeglut_std.h>
#include <GL/freeglut_ext.h>
#include <Rigid.h>

#if !defined(GLUT_WHEEL_UP)
#  define GLUT_WHEEL_UP   3
#  define GLUT_WHEEL_DOWN 4
#endif

namespace robot {

class Gui {
public:

    void initVisual() {
//        DrawBBox box = m_robot->getDrawBBox();
        Eigen::Vector3d min(-200, -400, 0);// = box.getMinBBox();
        Eigen::Vector3d max(600, 400, 800);// = box.getMaxBBox();

        double simulation_size = (max-min).norm();
        Eigen::Vector3d simulation_center = (min + max) * 0.5f;

        m_light0_position = simulation_center + Eigen::Vector3d(0.0f,2.0f,0.0f)*simulation_size;
        m_light1_position = simulation_center + Eigen::Vector3d(3.0f,-0.5f,-1.0f)*simulation_size;

        Eigen::Vector4d light_ambient(0.2f, 0.2f, 0.2f, 1.0f);
        Eigen::Vector4d light0_color(0.75f, 0.75f, 0.9f, 1.0f);
        Eigen::Vector4d light1_color(0.4f, 0.4f ,0.4f ,1.0f);

        GLfloat    vzero[4] = {0, 0, 0, 0};
        GLfloat    vone[4] = {1, 1, 1, 1};

        GLfloat    light_ambient_ptr[4] = {(GLfloat) light_ambient[0],(GLfloat)  light_ambient[1],(GLfloat)  light_ambient[2],(GLfloat) light_ambient[3]};
        GLfloat    light0_color_ptr[4] = {(GLfloat) light0_color[0],(GLfloat)  light0_color[1],(GLfloat)  light0_color[2],(GLfloat) light0_color[3]};
        GLfloat    light0_position_ptr[4] = {(GLfloat) m_light0_position[0],(GLfloat)  m_light0_position[1],(GLfloat)  m_light0_position[2],(GLfloat) 1.0};

        GLfloat    light1_color_ptr[4] = {(GLfloat) light1_color[0],(GLfloat)  light1_color[1],(GLfloat)  light1_color[2],(GLfloat) light1_color[3]};
        GLfloat    light1_position_ptr[4] = {(GLfloat) m_light1_position[0],(GLfloat)  m_light1_position[1],(GLfloat)  m_light1_position[2],(GLfloat) 1.0};

        // Set light model
        glLightModeli(GL_LIGHT_MODEL_LOCAL_VIEWER, GL_FALSE);
        glLightModeli(GL_LIGHT_MODEL_TWO_SIDE, GL_FALSE);
        glLightModelfv(GL_LIGHT_MODEL_AMBIENT, light_ambient_ptr);

        // Setup 'light 0'
        glEnable(GL_LIGHT0);
        glLightfv(GL_LIGHT0, GL_AMBIENT, vzero);
        glLightfv(GL_LIGHT0, GL_DIFFUSE, light0_color_ptr);
        glLightfv(GL_LIGHT0, GL_SPECULAR, light0_color_ptr);
        glLightfv(GL_LIGHT0, GL_POSITION, light0_position_ptr);

        // Setup 'light 1'
        glEnable(GL_LIGHT1);
        glLightfv(GL_LIGHT1, GL_AMBIENT, vzero);
        glLightfv(GL_LIGHT1, GL_DIFFUSE, light1_color_ptr);
        glLightfv(GL_LIGHT1, GL_SPECULAR, light1_color_ptr);
        glLightfv(GL_LIGHT1, GL_POSITION, light1_position_ptr);

        // Enable color tracking
        glMaterialfv(GL_FRONT, GL_AMBIENT, vone);
        glMaterialfv(GL_FRONT, GL_DIFFUSE, vone);
        glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);
        glEnable(GL_COLOR_MATERIAL);
        glShadeModel(GL_SMOOTH);

        // disable specular
        //glMaterialfv(GL_FRONT, GL_SPECULAR, vzero);
        glMaterialfv(GL_FRONT, GL_SPECULAR, vone);
        glMateriali(GL_FRONT, GL_SHININESS, 100);

        glEnableClientState(GL_VERTEX_ARRAY);
        //glDisableClientState(GL_NORMAL_ARRAY);

        m_camera_lookat = simulation_center;
        m_camera_lookat[2] += simulation_size*0.1f;
        m_camera_distance = simulation_size*1.2f;
        m_camera_direction = Eigen::Vector3d(1.0f,0.25f,1.0f);
        m_camera_direction.normalize();
        m_camera_position = simulation_center + m_camera_direction * m_camera_distance;

        glDepthFunc(GL_LEQUAL);
        glClearDepth(1);
        glEnable(GL_DEPTH_TEST);
        //glHint(GL_PERSPECTIVE_CORRECTION_HINT, GL_NICEST);
        glEnable(GL_LINE_SMOOTH);
        glEnable(GL_POINT_SMOOTH);

        // Enable color tracking
        glMaterialfv(GL_FRONT, GL_AMBIENT, vone);
        glMaterialfv(GL_FRONT, GL_DIFFUSE, vone);
        glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);
        glEnable(GL_COLOR_MATERIAL);
        glShadeModel(GL_SMOOTH);

        // disable specular
        //glMaterialfv(GL_FRONT, GL_SPECULAR, vzero);
        glMaterialfv(GL_FRONT, GL_SPECULAR, vone);
        glMateriali(GL_FRONT, GL_SHININESS, 100);

        glEnableClientState(GL_VERTEX_ARRAY);
    }

    void rotateCamera(int dx,int dy) {
        Eigen::Vector3d vx = m_camera_direction.cross(Eigen::Vector3d(0,1,0));
        Eigen::Vector3d vy = vx.cross(m_camera_direction);
        vx.normalize();
        vy.normalize();
        m_camera_direction += (vx*dx + vy*dy)*0.005;
        m_camera_direction.normalize();
    }

    void translateCamera(int dx,int dy) {
        Eigen::Vector3d vx = m_camera_direction.cross(Eigen::Vector3d(0,1,0));
        Eigen::Vector3d vy = vx.cross(m_camera_direction);
        vx.normalize();
        vy.normalize();

        m_camera_lookat += (vx*dx + vy*dy)*(m_camera_distance*0.001);
    }

    void zoomCamera(int /*dx*/,int dy) {
        Eigen::Vector3d vx = m_camera_direction.cross(Eigen::Vector3d(0,1,0));
        Eigen::Vector3d vy = vx.cross(m_camera_direction);
        vx.normalize();
        vy.normalize();

        m_camera_distance *= pow(0.99,dy);
    }

    void motion(int x, int y) {
        int dx = x - m_mouse_x;
        int dy = y - m_mouse_y;

        m_mouse_x = x;
        m_mouse_y = y;

        if (m_camera_mode == 0) rotateCamera(dx,dy);
        else if (m_camera_mode == 1) translateCamera(dx,dy);
        else if (m_camera_mode == 2) zoomCamera(dx,dy);
    }

    void mouse(int button, int state, int x, int y) {
        m_camera_mode = -1;
        motion(x,y);

        switch(button)
        {
            case GLUT_LEFT_BUTTON :
                if (state == GLUT_DOWN) m_camera_mode = 0;
                break;
            case GLUT_RIGHT_BUTTON :
                if (state == GLUT_DOWN) m_camera_mode = 1;
                break;
            case GLUT_WHEEL_UP :
                zoomCamera(0,10);
                break;
            case GLUT_WHEEL_DOWN :
                zoomCamera(0,-10);
                break;
        }
    }

    void display() {
        double first_time = glutGet(GLUT_ELAPSED_TIME);

        glMatrixMode   ( GL_MODELVIEW );  // Select The Model View Matrix
        glLoadIdentity ( );               // Reset The Model View Matrix

        m_camera_position = m_camera_lookat + m_camera_direction * m_camera_distance;
        gluLookAt(m_camera_position[0], m_camera_position[1], m_camera_position[2],
                  m_camera_lookat[0], m_camera_lookat[1], m_camera_lookat[2],
                  0, 1, 0);

        GLfloat    light0_position_ptr[4] = {(GLfloat) m_light0_position[0],(GLfloat)  m_light0_position[1],(GLfloat)  m_light0_position[2],(GLfloat) 1.0};
        GLfloat    light1_position_ptr[4] = {(GLfloat) m_light1_position[0],(GLfloat)  m_light1_position[1],(GLfloat)  m_light1_position[2],(GLfloat) 1.0};


        glLightfv(GL_LIGHT0, GL_POSITION, light0_position_ptr);
        glLightfv(GL_LIGHT1, GL_POSITION, light1_position_ptr);

        glClear ( GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT );

//        m_robot->draw();

        double N[4][4];
        glMatrixMode(GL_MODELVIEW);
        glPushMatrix();

        glColor3f(1.0,1.0,1.0);

        drawMesh(0);
//        m_meshes[0]->draw();
        for (unsigned i=1;i<meshes.size();i++) {
            Rigid M1 = Rigid::getLinkTransformation(theta[i - 1],
                                                    alpha[i - 1],
                                                    offset[i - 1],
                                                    length[i - 1],
                                                    m_actualJoints[i - 1]);

//            std::cout << "M" << i << "=" << M1.center << std::endl;
            M1.writeOpenGlMatrix((double*)N);

            glMultMatrixd((double*)N);
//            m_meshes[i]->draw();
            drawMesh(i);
        }

        glPopMatrix();


        glDisable(GL_LIGHTING);
        glColor3f(1.0,0.0,1.0);
        glBegin(GL_LINES);
        glLineWidth(5);

//        const Eigen::Vector3d & min = s_robot->d_bbox.getValue().getMinBBox();
//        const Eigen::Vector3d & max = s_robot->d_bbox.getValue().getMaxBBox();
        Eigen::Vector3d min(-200, -400, 0);// = box.getMinBBox();
        Eigen::Vector3d max(600, 400, 800);// = box.getMaxBBox();

        glVertex3d(min[0],min[1],min[2]);
        glVertex3d(min[0],min[1],max[2]);

        glVertex3d(min[0],min[1],max[2]);
        glVertex3d(max[0],min[1],max[2]);

        glVertex3d(max[0],min[1],max[2]);
        glVertex3d(max[0],min[1],min[2]);

        glVertex3d(max[0],min[1],min[2]);
        glVertex3d(min[0],min[1],min[2]);


        glVertex3d(min[0],max[1],min[2]);
        glVertex3d(min[0],max[1],max[2]);

        glVertex3d(min[0],max[1],max[2]);
        glVertex3d(max[0],max[1],max[2]);

        glVertex3d(max[0],max[1],max[2]);
        glVertex3d(max[0],max[1],min[2]);

        glVertex3d(max[0],max[1],min[2]);
        glVertex3d(min[0],max[1],min[2]);


        glVertex3d(min[0],min[1],min[2]);
        glVertex3d(min[0],max[1],min[2]);

        glVertex3d(min[0],min[1],max[2]);
        glVertex3d(min[0],max[1],max[2]);

        glVertex3d(max[0],min[1],max[2]);
        glVertex3d(max[0],max[1],max[2]);

        glVertex3d(max[0],min[1],min[2]);
        glVertex3d(max[0],max[1],min[2]);


        glEnd();


        glutSwapBuffers();

        double ellapsed = glutGet(GLUT_ELAPSED_TIME) - first_time;

        const double FPS = 30;
        if (ellapsed < 1000000.0/FPS)
            usleep((1000000 - ellapsed)/FPS);

        glutPostRedisplay();
    }

    inline void drawMesh(unsigned i) {
        double * X = meshes[i].position.data();
        unsigned * triangles = meshes[i].triangles.data();
      //  std::vector<TTexCoord> & textures = m_textures;

      //  glDisable(GL_LIGHTING);
        glEnable(GL_LIGHTING);
        glEnable(GL_CULL_FACE);

        glVertexPointer(3, GL_DOUBLE, 0, X);

      //  if (!flag.isActive(DisplayFlag::WIREFRAME)) {
        glDrawElements(GL_TRIANGLES, meshes[i].triangles.size(), GL_UNSIGNED_INT, triangles);
      //  } else {
      //      glDrawElements(GL_LINES, lines.size() * TLine::size(), GL_UNSIGNED_INT, &lines[0]);
      //  }

        glDisable(GL_LIGHTING);
        glDisable(GL_CULL_FACE);
    }

    void reshape(int w, int h) {
//        DrawBBox box = m_robot->getDrawBBox();
        const Eigen::Vector3d min(-200,-400,0);// = box.getMinBBox();
        const Eigen::Vector3d max(600,400,800);// = box.getMaxBBox();

        double simulation_size = (max-min).norm();

        m_window_width = w;
        m_window_height = h;

        glViewport(0, 0, w, h);
        glMatrixMode   ( GL_PROJECTION );  // Select The Projection Matrix
        glLoadIdentity ( );                // Reset The Projection Matrix
        gluPerspective ( 40, (GLdouble)w / (GLdouble)h, 0.001*simulation_size, 100.0*simulation_size );
        glMatrixMode   ( GL_MODELVIEW );  // Select The Model View Matrix
    }

    Eigen::Vector3d m_camera_position;
    Eigen::Vector3d m_camera_lookat;
    Eigen::Vector3d m_camera_direction;
    double m_camera_distance;
    int m_mouse_x;
    int m_mouse_y;
    int m_camera_mode;
    int m_window_width = 800;
    int m_window_height = 600;
    Eigen::Vector3d m_light0_position;
    Eigen::Vector3d m_light1_position;

    struct Mesh {
        std::vector<double> position;
        std::vector<unsigned> triangles;
    };

    std::vector<double> theta;
    std::vector<double> alpha;
    std::vector<double> offset;
    std::vector<double> length;
    std::vector<Mesh> meshes;

    Eigen::VectorXd m_actualJoints;


};

}
