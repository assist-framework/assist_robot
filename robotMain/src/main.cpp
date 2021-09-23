#include <BaseRobot.h>

int main(int argc, char* argv[]) {
    robot::BaseRobot::create("/home/hadrien/travail/ros2_robot/mrv1a/mrv1a.cfg");

//    rclcpp::init(argc, argv);
//    rclcpp::NodeOptions options;

//    rclcpp::spin(std::make_shared<robot::MRV1A_driver>(options));
//    rclcpp::shutdown();
    return 0;
}

