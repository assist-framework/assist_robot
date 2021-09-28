#include <JointInterpolationNode.h>

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);

    rclcpp::NodeOptions options;
    rclcpp::spin(std::make_shared<robot::JointInterpolationNode>("JointInterpolationNode", options));
    rclcpp::shutdown();

    return 0;
}

