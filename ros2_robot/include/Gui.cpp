#include <Gui.h>
#include <BaseRobot.h>

#include <unistd.h>

#include <thread>
#include <GL/glew.h>
#include <GL/gl.h>
#include <GL/glu.h>
#include <GL/glut.h>
#include <GL/freeglut_std.h>
#include <GL/freeglut_ext.h>
#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>

#if !defined(GLUT_WHEEL_UP)
#  define GLUT_WHEEL_UP   3
#  define GLUT_WHEEL_DOWN 4
#endif

namespace robot {

static Eigen::Vector3d s_camera_position;
static Eigen::Vector3d s_camera_lookat;
static Eigen::Vector3d s_camera_direction;
static double s_camera_distance;
static int s_mouse_x;
static int s_mouse_y;
static int s_camera_mode;
static int s_window_width = 800;
static int s_window_height = 600;
static std::thread * s_thread = NULL;
static robot::BaseRobot * s_robot = NULL;

//class ComputeBBoxVistor : public sofa::simulation::Visitor {
//public:

//    ComputeBBoxVistor()
//    : sofa::simulation::Visitor(core::ExecParams::defaultInstance()) {}

//    Visitor::Result processNodeTopDown(simulation::Node* node) override {
//        for_each(this, node, node->object, &ComputeBBoxVistor::processObject);
//        return RESULT_CONTINUE;
//    }

//    void processObject(simulation::Node*, sofa::core::objectmodel::BaseObject* obj) {
//        obj->computeBBox(core::ExecParams::defaultInstance());
//        box.include(obj->f_bbox.getValue());
//    }

//    virtual const char* getClassName() const override {return "ComputeBBoxVistor";}

//    sofa::type::BoundingBox box;
//};

static void initVisual() {
    DrawBBox box = s_robot->drawBBox();
    const Eigen::Vector3d max = box.minBBox;
    const Eigen::Vector3d min = box.maxBBox;

    double simulation_size = (max-min).norm();
    Eigen::Vector3d simulation_center = (min + max) * 0.5f;

    s_camera_lookat = simulation_center;
    s_camera_lookat[2] += simulation_size*0.1f;
    s_camera_distance = simulation_size*1.2f;
    s_camera_direction = Eigen::Vector3d(1.0f,0.25f,1.0f);
    s_camera_direction.normalize();
    s_camera_position = simulation_center + s_camera_direction * s_camera_distance;

    glDepthFunc(GL_LEQUAL);
    glClearDepth(1);
    glEnable(GL_DEPTH_TEST);
    //glHint(GL_PERSPECTIVE_CORRECTION_HINT, GL_NICEST);
    glEnable(GL_LINE_SMOOTH);
    glEnable(GL_POINT_SMOOTH);

    GLfloat    vone[4] = {1, 1, 1, 1};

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

static void rotateCamera(int dx,int dy) {
    Eigen::Vector3d vx = s_camera_direction.cross(Eigen::Vector3d(0,1,0));
    Eigen::Vector3d vy = vx.cross(s_camera_direction);
    vx.normalize();
    vy.normalize();
    s_camera_direction += (vx*dx + vy*dy)*0.005;
    s_camera_direction.normalize();
}

static void translateCamera(int dx,int dy) {
    Eigen::Vector3d vx = s_camera_direction.cross(Eigen::Vector3d(0,1,0));
    Eigen::Vector3d vy = vx.cross(s_camera_direction);
    vx.normalize();
    vy.normalize();

    s_camera_lookat += (vx*dx + vy*dy)*(s_camera_distance*0.001);
}

static void zoomCamera(int /*dx*/,int dy) {
    Eigen::Vector3d vx = s_camera_direction.cross(Eigen::Vector3d(0,1,0));
    Eigen::Vector3d vy = vx.cross(s_camera_direction);
    vx.normalize();
    vy.normalize();

    s_camera_distance *= pow(0.99,dy);
}

static void _motion(int x, int y) {
    int dx = x - s_mouse_x;
    int dy = y - s_mouse_y;

    s_mouse_x = x;
    s_mouse_y = y;

    if (s_camera_mode == 0) rotateCamera(dx,dy);
    else if (s_camera_mode == 1) translateCamera(dx,dy);
    else if (s_camera_mode == 2) zoomCamera(dx,dy);
}

static void _mouse(int button, int state, int x, int y) {
    s_camera_mode = -1;
    _motion(x,y);

    switch(button)
    {
        case GLUT_LEFT_BUTTON :
            if (state == GLUT_DOWN) s_camera_mode = 0;
            break;
        case GLUT_RIGHT_BUTTON :
            if (state == GLUT_DOWN) s_camera_mode = 1;
            break;
        case GLUT_WHEEL_UP :
            zoomCamera(0,10);
            break;
        case GLUT_WHEEL_DOWN :
            zoomCamera(0,-10);
            break;
    }
}

static void _display() {
    double first_time = glutGet(GLUT_ELAPSED_TIME);

    glMatrixMode   ( GL_MODELVIEW );  // Select The Model View Matrix
    glLoadIdentity ( );               // Reset The Model View Matrix

    s_camera_position = s_camera_lookat + s_camera_direction * s_camera_distance;
    gluLookAt(s_camera_position[0], s_camera_position[1], s_camera_position[2],
              s_camera_lookat[0], s_camera_lookat[1], s_camera_lookat[2],
              0, 1, 0);

    glClear ( GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT );
//    glDisable(GL_LIGHTING);

//    std::cout << "POS = " << s_camera_position << std::endl;

    s_robot->draw();

    glutSwapBuffers();

    double ellapsed = glutGet(GLUT_ELAPSED_TIME) - first_time;

    const double FPS = 30;
    if (ellapsed < 1000000.0/FPS)
        usleep((1000000 - ellapsed)/FPS);

    glutPostRedisplay();
}

static void _reshape(int w, int h) {
    DrawBBox box = s_robot->drawBBox();
    const Eigen::Vector3d max = box.minBBox;
    const Eigen::Vector3d min = box.maxBBox;

    double simulation_size = (max-min).norm();

    s_window_width = w;
    s_window_height = h;

    glViewport(0, 0, w, h);
    glMatrixMode   ( GL_PROJECTION );  // Select The Projection Matrix
    glLoadIdentity ( );                // Reset The Projection Matrix
    gluPerspective ( 40, (GLdouble)w / (GLdouble)h, 0.001*simulation_size, 100.0*simulation_size );
    glMatrixMode   ( GL_MODELVIEW );  // Select The Model View Matrix
}


static void glut_loop() {
    char *myargv [1];
    int myargc=1;
    myargv [0]=strdup ("ros2_robot");
    glutInit(&myargc, myargv);
//    glutInit(0, NULL);

    glutInitWindowSize(s_window_width, s_window_height);
    glutInitDisplayString("rgba depth>=16 double samples");

    glutCreateWindow("glutsofa");
    glutReshapeFunc ( _reshape );
    glutDisplayFunc ( _display );
//        glutIdleFunc ( _idle );
    glutMouseFunc ( _mouse );
    glutMotionFunc ( _motion );
//    glutKeyboardFunc ( _keyboard );
//    glutSpecialFunc ( _special );
    glewInit();

    initVisual();

    glutSetOption(GLUT_ACTION_ON_WINDOW_CLOSE, GLUT_ACTION_CONTINUE_EXECUTION);

    glutMainLoop();
}

void Gui::openGui(robot::BaseRobot * robot) {
    if (s_thread) {
        glutLeaveMainLoop();
        delete s_thread;
    }

    std::cout << "OPEN GUI" << std::endl;
    s_robot = robot;
    s_thread = new std::thread(glut_loop);

    /*
     *
     *
    static std::atomic<bool> s_process = false;
    static std::atomic<bool> s_stop = true;
    static std::thread * s_glut_loop = NULL;

    auto glut_loop = [&] () {
        while (true) {
            char *myargv [1];
            int myargc=1;
            myargv [0]=strdup ("sofaFromPython");
            glutInit(&myargc, myargv);

            if (s_process) glutMainLoopEvent();
            else s_stop = true;
        }
    };

    s_process = false;
    if (s_glut_loop == NULL) s_glut_loop = new std::thread(glut_loop);
    while (! s_stop) ;



    glutInitWindowSize(800, 600);
    glutInitDisplayString("rgba depth>=16 double samples");
    int winid = glutCreateWindow("loading");
//    glutReshapeFunc ( _reshape );
//    glutDisplayFunc ( _display );
//    glutIdleFunc ( _idle );
//    glutMouseFunc ( _mouse );
//    glutMotionFunc ( _motion );
////    glutKeyboardFunc ( _keyboard );
////    glutSpecialFunc ( _special );
//    glewInit();

//    initVisual();

    s_stop = true;
    s_process = true;

    */
}

}
