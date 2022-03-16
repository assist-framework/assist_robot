#include <KeyController.h>

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions options;

    if (argc != 2) {
        std::cerr << "You need to specify the robot to listen" << std::endl;
        return 0;
    }

    rclcpp::spin(std::make_shared<robot::KeyController>("KeyController",argv[1], options));
    rclcpp::shutdown();
    return 0;
}

