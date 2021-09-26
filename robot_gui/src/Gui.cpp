#include <Gui.h>
#include <memory>

static std::shared_ptr<robot::Gui> s_gui;

static void _motion(int x, int y) { s_gui->motion(x,y); }

static void _mouse(int button, int state, int x, int y) { s_gui->mouse(button,state,x,y); }

static void _display() { s_gui->display(); }

static void _reshape(int w, int h) { s_gui->reshape(w,h); }

static void glut_loop() {
    char *myargv [1];
    int myargc=1;
    myargv [0]=strdup ("ros2_robot");
    glutInit(&myargc, myargv);
//    glutInit(0, NULL);

    glutInitWindowSize(s_gui->m_window_width, s_gui->m_window_height);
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

    glutSetOption(GLUT_ACTION_ON_WINDOW_CLOSE, GLUT_ACTION_CONTINUE_EXECUTION);

    glutMainLoop();
}

int main(int argc, char* argv[]) {

    rclcpp::init(argc, argv);
    rclcpp::NodeOptions options;
    s_gui = std::make_shared<robot::Gui>(options);

    new std::thread([=]() {
            rclcpp::spin(s_gui);
            rclcpp::shutdown();
        }
    );

    glut_loop();

    return 0;
}

