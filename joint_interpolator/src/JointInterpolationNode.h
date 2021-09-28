#pragma once

#include <unistd.h>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

namespace robot {

class JointInterpolationNode : public rclcpp::Node {
public:

//    rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr sub_input_pos;
    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub_input_joint;
    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub_robot_joint;

    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_robot_joint;

    JointInterpolationNode(const char * name, const rclcpp::NodeOptions &options) : Node(name,options) {
        this->declare_parameter<std::string>("robot","defaultRobot");
        this->declare_parameter<double>("interpolation", 0.0001);
        std::string robot = get_parameter("robot").as_string();

        if (robot.empty()) {
            std::cerr << "Error you need to specify the robot name with parameter 'robot'" << std::endl;
            return;
        }

        m_norm = 0.0;

        std::string topic_input_joint = get_name() + std::string("___input_joint");
//        std::string topic_input_pos = get_name() + std::string("___input_pos");

        std::string topic_robot_joint = robot + std::string("___output_joint");
        std::string topic_command_joint = robot + std::string("___input_joint");

        sub_input_joint = this->create_subscription<std_msgs::msg::Float64MultiArray>(topic_input_joint.c_str(), 1,
        [=](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
            if (msg->data.size() != m_robotJoint.size()) {
                std::cerr << "Inconsistent size, cannot interpolate " << msg->data.size() << " " << m_robotJoint.size() << std::endl;
                return;
            }

            //compute the distance with the desired command
            m_inputJoint=m_robotJoint;
            m_targetJoint.resize(msg->data.size());
            m_norm=0.0;
            for (unsigned i=0;i<msg->data.size();i++) {
                m_targetJoint[i] = msg->data[i];
                m_norm+=m_targetJoint[i]-m_inputJoint[i];
            }
            m_norm=sqrt(m_norm);
        });

        sub_robot_joint = this->create_subscription<std_msgs::msg::Float64MultiArray>(topic_robot_joint.c_str(), 1,
        [=](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
            m_robotJoint.resize(msg->data.size());
            for (unsigned i=0;i<msg->data.size();i++) m_robotJoint[i] = msg->data[i];
        });

        pub_robot_joint   = this->create_publisher<std_msgs::msg::Float64MultiArray>(topic_command_joint.c_str(), 1);

        std::chrono::duration<int,std::milli> frequency(10);
        m_update_timer = create_wall_timer(frequency, [=]() {
            if (m_norm <= 0.000000001) return;

            double inc_step = get_parameter("interpolation").get_value<double>();

            //do the joint interpolation
            std_msgs::msg::Float64MultiArray msgJoint;
            msgJoint.data.resize(m_inputJoint.size());

            for (unsigned i=0;i<m_inputJoint.size();i++) {
                double diff = m_targetJoint[i]-m_inputJoint[i];
                m_norm+=diff*diff;

                if (diff<0) m_inputJoint[i] -= std::min(inc_step, -diff);
                else if (diff>0) m_inputJoint[i] += std::min(inc_step, diff);

                msgJoint.data[i] = m_inputJoint[i];
            }

            m_norm=sqrt(m_norm);

            pub_robot_joint->publish(msgJoint);
        });
    }


private:
    std::vector<double> m_robotJoint;
    std::vector<double> m_targetJoint;
    std::vector<double> m_inputJoint;
    double m_norm;
    rclcpp::TimerBase::SharedPtr m_update_timer;
};

}
