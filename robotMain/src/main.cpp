#include <BaseRobot.h>
#include <Gui.h>

int main(int argc, char* argv[]) {
    auto robot = robot::BaseRobot::create("/home/hadrien/travail/ros2_robot/mrv1a/mrv1a.cfg");

    robot->inverseModel(Eigen::Vector3d(289.204,-3.56219,500),Eigen::Quaterniond(0.0581006,-0.0769437,0.995339,-0.0021644));

    robot::Gui::openGui(robot.get());



//    rclcpp::init(argc, argv);
//    rclcpp::NodeOptions options;

//    rclcpp::spin(std::make_shared<robot::MRV1A_driver>(options));
//    rclcpp::shutdown();
    return 0;
}

