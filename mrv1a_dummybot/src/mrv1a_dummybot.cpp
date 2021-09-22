#include <mrv1a_dummybot.h>

int main(int argc, char* argv[])
{
    std::cout << "LAUNCH DUMMYBOT" << std::endl;
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions options;
    rclcpp::spin(std::make_shared<robot::MRV1A_dummybot>(options));
    rclcpp::shutdown();
    return 0;
}

