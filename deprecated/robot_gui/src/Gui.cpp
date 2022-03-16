#include <Gui.h>

static robot::Gui s_gui;

static void _motion(int x, int y) { s_gui.motion(x,y); }

static void _mouse(int button, int state, int x, int y) { s_gui.mouse(button,state,x,y); }

static void _display() { s_gui.display(); }

static void _reshape(int w, int h) { s_gui.reshape(w,h); }

int main(int argc, char* argv[]) {
    char *myargv [1];
    int myargc=1;
    myargv [0]=strdup ("robot_gui");
    glutInit(&myargc, myargv);
//    glutInit(0, NULL);

    glutInitWindowSize(s_gui.getWidth(), s_gui.getHeight());
    glutInitDisplayString("rgba depth>=16 double samples");

    glutCreateWindow("robot_gui");
    glutReshapeFunc ( _reshape );
    glutDisplayFunc ( _display );
//        glutIdleFunc ( _idle );
    glutMouseFunc ( _mouse );
    glutMotionFunc ( _motion );
    glewInit();

    glutSetOption(GLUT_ACTION_ON_WINDOW_CLOSE, GLUT_ACTION_CONTINUE_EXECUTION);

    rclcpp::init(argc, argv);
    rclcpp::NodeOptions options;
    auto node = std::make_shared<rclcpp::Node>("robot_gui", options);
    for (int i=1;i<argc;i++) s_gui.addRobot(std::make_shared<robot::Robot>(argv[i],node));

    new std::thread([=]() {
        rclcpp::spin(node);
        rclcpp::shutdown();
    });

    s_gui.initVisual();
    glutMainLoop();

    return 0;
}

