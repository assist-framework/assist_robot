#include <Gui.h>

static std::shared_ptr<robot::Gui> s_gui;

static void _motion(int x, int y) { s_gui->motion(x,y); }

static void _mouse(int button, int state, int x, int y) { s_gui->mouse(button,state,x,y); }

static void _display() { s_gui->display(); }

static void _reshape(int w, int h) { s_gui->reshape(w,h); }

static void _keyboard(unsigned char key, int x, int y) { s_gui->keyboard(key,x,y); }

static void _special(int key, int x, int y) { s_gui->special(key,x,y); }

static void glut_loop() {
    char *myargv [1];
    int myargc=1;
    myargv [0]=strdup ("robot_gui");
    glutInit(&myargc, myargv);
//    glutInit(0, NULL);

    glutInitWindowSize(s_gui->getWidth(), s_gui->getHeight());
    glutInitDisplayString("rgba depth>=16 double samples");

    glutCreateWindow("robot_gui");
    glutReshapeFunc ( _reshape );
    glutDisplayFunc ( _display );
//        glutIdleFunc ( _idle );
    glutMouseFunc ( _mouse );
    glutMotionFunc ( _motion );
    glutKeyboardFunc ( _keyboard );
    glutSpecialFunc ( _special );
    glewInit();

    glutSetOption(GLUT_ACTION_ON_WINDOW_CLOSE, GLUT_ACTION_CONTINUE_EXECUTION);

    s_gui->initVisual();

    glutMainLoop();
}

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions options;

    if (argc != 2) {
        std::cerr << "You need to specify the robot to draw" << std::endl;
        return 0;
    }

    s_gui = std::make_shared<robot::Gui>("ros_gui",argv[1],options);

    new std::thread([=]() {
        rclcpp::spin(s_gui);
        rclcpp::shutdown();
    });

    glut_loop();

    return 0;
}

