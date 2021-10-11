#pragma once

#include <RobotNode.h>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <Rigid.h>
#include <string>

namespace robot {

class RobotJointPublisher : public Publisher {
public:

  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr p_robot_joints_pub;

  RobotJointPublisher(RobotNode * node) {
    std::string topic_name = node->get_name() + std::string("/output/joint");
//                             rclcpp::expand_topic_or_service_name("output/joint", node->get_name(), node->get_namespace());

    p_robot_joints_pub = node->create_publisher<std_msgs::msg::Float64MultiArray>(topic_name.c_str(), 1);

    node->addPublisher(this);
  }

  void publish() override {
    std_msgs::msg::Float64MultiArray msgJoint;

    const Eigen::VectorXd & joint = getJoints();

    msgJoint.data.resize(joint.size());
    for (unsigned i=0;i<joint.size();i++) msgJoint.data[i] = joint[i];

    p_robot_joints_pub->publish(msgJoint);
  }

  virtual const RobotInterface::Joint getJoints() = 0;

};

}
