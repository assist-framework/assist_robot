#include <Gui.h>
#include <memory>
#include <ros2_robot_msgs/srv/robot_model.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

static robot::Gui s_gui;

static void _motion(int x, int y) { s_gui.motion(x,y); }

static void _mouse(int button, int state, int x, int y) { s_gui.mouse(button,state,x,y); }

static void _display() { s_gui.display(); }

static void _reshape(int w, int h) { s_gui.reshape(w,h); }

static void glut_loop() {
    char *myargv [1];
    int myargc=1;
    myargv [0]=strdup ("ros2_robot");
    glutInit(&myargc, myargv);
//    glutInit(0, NULL);

    glutInitWindowSize(s_gui.m_window_width, s_gui.m_window_height);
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

    s_gui.initVisual();

    glutMainLoop();
}

int main(int argc, char* argv[]) {
    using namespace std::chrono_literals;

    rclcpp::init(argc, argv);
    rclcpp::NodeOptions options;
    std::shared_ptr<rclcpp::Node> node = std::make_shared<rclcpp::Node>("ros_gui");

    rclcpp::Client<ros2_robot_msgs::srv::RobotModel>::SharedPtr client =
      node->create_client<ros2_robot_msgs::srv::RobotModel>("service/model");

    auto request = std::make_shared<ros2_robot_msgs::srv::RobotModel::Request>();

    while (!client->wait_for_service(1s)) {
      if (!rclcpp::ok()) {
        RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Interrupted while waiting for the service. Exiting.");
        return 0;
      }
      RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "service not available, waiting again...");
    }

    client->async_send_request(request,
    [=](rclcpp::Client<ros2_robot_msgs::srv::RobotModel>::SharedFuture future) {
        auto result = future.get();

        s_gui.m_actualJoints.resize(result->theta.size());
        s_gui.theta.resize(result->theta.size());
        s_gui.alpha.push_back(result->alpha.size());
        s_gui.offset.push_back(result->offset.size());
        s_gui.length.push_back(result->length.size());

        for (unsigned i=0;i<s_gui.theta.size();i++) s_gui.theta[i] = result->theta[i];
        for (unsigned i=0;i<s_gui.alpha.size();i++) s_gui.alpha[i] = result->alpha[i];
        for (unsigned i=0;i<s_gui.offset.size();i++) s_gui.offset[i] = result->offset[i];
        for (unsigned i=0;i<s_gui.length.size();i++) s_gui.length[i] = result->length[i];

        s_gui.meshes.resize(result->meshes.size());
        for (unsigned i=0;i<result->meshes.size();i++) {
            robot::Gui::Mesh & mesh = s_gui.meshes[i];
            mesh.position.resize(result->meshes[i].position.size());
            mesh.triangles.resize(result->meshes[i].triangles.size());

            for (unsigned j=0;j<mesh.position.size();j++) mesh.position[j] = result->meshes[i].position[j];
            for (unsigned j=0;j<mesh.triangles.size();j++) mesh.triangles[j] = result->meshes[i].triangles[j];
        }
    });


    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr r_joints_sub;
    r_joints_sub = node->create_subscription<std_msgs::msg::Float64MultiArray>("output/joints", 1,
    [=](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
      s_gui.m_actualJoints.resize(msg->data.size());
      for (unsigned i=0;i<msg->data.size();i++) s_gui.m_actualJoints[i] = msg->data[i];
    });

    new std::thread([=]() {
        rclcpp::spin(node);
        rclcpp::shutdown();
    });

    glut_loop();

    return 0;
}

