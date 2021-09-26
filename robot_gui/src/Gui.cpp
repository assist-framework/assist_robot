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
    using namespace std::chrono_literals;

    rclcpp::init(argc, argv);
    rclcpp::NodeOptions options;
    std::shared_ptr<rclcpp::Node> node = std::make_shared<rclcpp::Node>("ros_gui");

    rclcpp::Client<ros2_robot_msgs::srv::RobotModel>::SharedPtr client =
      node->create_client<ros2_robot_msgs::srv::RobotModel>("add_two_ints");

    while (!client->wait_for_service(1s)) {
        if (!rclcpp::ok()) {
          RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Interrupted while waiting for the service. Exiting.");
//          return 0;
        }
    }


//    void getModel() {
    auto request = std::make_shared<ros2_robot_msgs::srv::RobotModel::Request>();

//        r_model_sub->async_send_request(request,
//        [=](rclcpp::Client<ros2_robot_msgs::srv::RobotModel>::SharedFuture future) {
//            auto result = future.get();
//            std::cout << result->alpha.size() << std::endl;
//            std::cout << result->meshes.size() << std::endl;

//        });
    // Wait for the result.
    auto result = client->async_send_request(request);
    if (rclcpp::spin_until_future_complete(node, result) == rclcpp::FutureReturnCode::SUCCESS) {
//            RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Sum: %ld", result.get()->sum);
        std::cout << "RECEIVE MESSAGE" << std::endl;
        std::cout << result.get()->alpha.size() << std::endl;
        std::cout << result.get()->meshes.size() << std::endl;

    } else {
        RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Failed to call service add_two_ints");
    }

//        [=](const ros2_robot_msgs::msg::RobotModel::SharedPtr msg) {
//          std::cout << "RECEIVE MESSAGE" << std::endl;
//          std::cout << msg->alpha.size() << std::endl;
//          std::cout << msg->meshes.size() << std::endl;
//        });
//    }

//    auto result = client->async_send_request(request);
//    // Wait for the result.
//    if (rclcpp::spin_until_future_complete(node, result) ==
//    rclcpp::FutureReturnCode::SUCCESS)
//    {
//    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Sum: %ld", result.get()->sum);
//    } else {
//    RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Failed to call service add_two_ints");
//    }

//    new std::thread([=]() {
//            rclcpp::spin(s_gui);
//            rclcpp::shutdown();
//        }
//    );

//    s_gui->getModel();

//    glut_loop();

    return 0;
}

