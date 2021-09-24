#include <mrv1a_driver.h>

int main(int argc, char* argv[])
{
    std::cout << "LAUNCH DRIVER2" << std::endl;
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions options;
qsdq
    rclcpp::spin(std::make_shared<robot::MRV1A_driver>(options));
    rclcpp::shutdown();
    return 0;
}

