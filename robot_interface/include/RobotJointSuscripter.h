#pragma once

#include <RobotNode.h>

namespace robot {

class RobotJointSuscripter {
public:
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr r_target_joints_sub;

  RobotJointSuscripter(RobotNode * robot) {
    std::string topic_input_joint = robot->get_name() + std::string("___input_joint");//rclcpp::expand_topic_or_service_name("input/joints", get_name(), get_namespace())

    r_target_joints_sub = robot->create_subscription<std_msgs::msg::Float64MultiArray>(topic_input_joint.c_str(), 1,
    [=](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
      RobotInterface::Joint joint;
      for (unsigned i=0;i<msg->data.size();i++) joint[i] = msg->data[i];
      moveJoint(robot->wrapAngles(joint));
    });
  }

  virtual void moveJoint(const RobotInterface::Joint & joint) = 0;

};

}
