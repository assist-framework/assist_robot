#include <MRV1A_driver.h>

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions options;
    auto node = std::make_shared<robot::MRV1A_driver>(options);
    node->init();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}

