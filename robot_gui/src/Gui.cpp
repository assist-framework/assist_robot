#include <Gui.h>

static std::shared_ptr<robot::Gui> s_gui;

static void _motion(int x, int y) { s_gui->motion(x,y); }

static void _mouse(int button, int state, int x, int y) { s_gui->mouse(button,state,x,y); }

static void _display() { s_gui->display(); }

static void _reshape(int w, int h) { s_gui->reshape(w,h); }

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
    glewInit();

    glutSetOption(GLUT_ACTION_ON_WINDOW_CLOSE, GLUT_ACTION_CONTINUE_EXECUTION);

    s_gui->initVisual();

    glutMainLoop();
}

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions options;

    std::vector<const char *> robot_names;
    for (int i=1;i<argc;i++) robot_names.push_back(argv[i]);

    if (robot_names.empty()) {
        std::cerr << "No robot to draw" << std::endl;
        return 0;
    }

    s_gui = std::make_shared<robot::Gui>("ros_gui",robot_names,options);

    new std::thread([=]() {
        rclcpp::spin(s_gui);
        rclcpp::shutdown();
    });

    glut_loop();

    return 0;
}

