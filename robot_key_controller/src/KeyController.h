#pragma once

#include <unistd.h>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <iostream>
#include <stdio.h>

namespace robot {

using namespace std::chrono_literals;

class KeyController : public rclcpp::Node {
public:
    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr r_joints_sub;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr r_joints_pub;

    KeyController(const char * name, const char * robot, const rclcpp::NodeOptions &options) : Node(name,options) {
        std::string topic_robot_joint = std::string("/") + robot + std::string("/output/joint");
        std::string topic_command_joint = std::string("/") + robot + std::string("/input/joint");

        r_joints_sub = this->create_subscription<std_msgs::msg::Float64MultiArray>(topic_robot_joint, 1,
        [=](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
            std::system("clear");
            m_joints.resize(msg->data.size());
            for (unsigned i=0;i<msg->data.size();i++) {
                m_joints[i] = msg->data[i];
                std::cout << m_joints[i] << " " << std::endl;
            }
        });

        r_joints_pub = this->create_publisher<std_msgs::msg::Float64MultiArray>(topic_command_joint, 1);

        m_update_timer = create_wall_timer(30ms, [=]() {
            if (m_sendJoints.empty()) return;

//            std::cout << "PUBLISH" << std::endl;
            std_msgs::msg::Float64MultiArray msgJoint;
            msgJoint.data.resize(m_sendJoints.size());
            for(unsigned i=0;i<m_sendJoints.size();i++) msgJoint.data[i]=m_sendJoints[i];
            m_sendJoints.clear();

            r_joints_pub->publish(msgJoint);
        });

        new std::thread([=]() {
            system("stty raw");//no waiting for enter in getchar
            std::system("clear");
            while (true) {
                getKey(getchar());
            }
        });
    }

    void transmit(unsigned id,double val) {
        if (id >= m_joints.size()) {
            std::cerr << "Error joint is too small" << std::endl;
            return;
        }

        std::cout << "KEY PRESSEND" << std::endl;
        m_sendJoints=m_joints;
        m_sendJoints[id] += val;
    }

    void getKey(char key) {
        if (key=='.') exit(0);

        if (m_joints.empty()) {
            std::cerr << "Empty joints" << std::endl;
            return;
        }

        double val = 0.001;

             if (key=='a') transmit(0,val);
        else if (key=='q') transmit(0,-val);

        else if (key=='z') transmit(1,val);
        else if (key=='s') transmit(1,-val);

        else if (key=='e') transmit(2,val);
        else if (key=='d') transmit(2,-val);

        else if (key=='r') transmit(3,val);
        else if (key=='f') transmit(3,-val);

        else if (key=='t') transmit(4,val);
        else if (key=='g') transmit(4,-val);

        else if (key=='y') transmit(5,val);
        else if (key=='h') transmit(5,-val);
    }

private:
    std::vector<double> m_joints;
    std::vector<double> m_sendJoints;
    rclcpp::TimerBase::SharedPtr m_update_timer;
};

}
