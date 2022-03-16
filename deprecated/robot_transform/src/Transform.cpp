#include <Transform.h>
#include <string>

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions options;

    if (argc != 2) {
        std::cerr << "You need to specify the robot to listen" << std::endl;
        return 0;
    }

    auto node = std::make_shared<robot::Transform>("Transform", argv[1], options);

    rclcpp::spin(node);
    rclcpp::shutdown();

    return 0;
}

