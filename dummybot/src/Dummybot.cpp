#include <Dummybot.h>

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);

    rclcpp::NodeOptions options;
    auto node = std::make_shared<robot::Dummybot>(options);
//    node->init();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}

