#pragma once

#include <RobotNode.h>

namespace robot {

class RobotJointSuscripter {
public:
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr r_target_joints_sub;

  RobotJointSuscripter(RobotNode * node) {
    std::string topic_name = node->get_name() + std::string("/input/joint");
//                             rclcpp::expand_topic_or_service_name("input/joint", node->get_name(), node->get_namespace());

    r_target_joints_sub = node->create_subscription<std_msgs::msg::Float64MultiArray>(topic_name.c_str(), 1,
    [=](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
      RobotInterface::Joint joint;
      joint.resize(msg->data.size());
      for (unsigned i=0;i<msg->data.size();i++) joint[i] = msg->data[i];
//      moveJoint(node->validateJoints(joint));
      moveJoint(joint);
    });
  }

  virtual void moveJoint(const RobotInterface::Joint & joint) = 0;

};

}
