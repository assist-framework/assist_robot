#include <mrv1a_dummybot.h>

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions options;
    rclcpp::spin(std::make_shared<robot::MRV1A_dummybot>(options));
    rclcpp::shutdown();
    return 0;
}

