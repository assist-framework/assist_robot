#pragma once

#include <RobotNode.h>

namespace robot {

class RobotPosSuscripter {
public:
  rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr r_target_pos_sub;

  RobotPosSuscripter(RobotNode * robot) {
    std::string topic_input_pos = robot->get_name() + std::string("___input_pos");//rclcpp::expand_topic_or_service_name("input/pos", get_name(), get_namespace())

    r_target_pos_sub = robot->create_subscription<geometry_msgs::msg::Pose>(topic_input_pos.c_str(), 1,
    [=](const geometry_msgs::msg::Pose::SharedPtr msg) {
      Eigen::Vector3d pos(msg->position.x,msg->position.y,msg->position.z);

      Eigen::Quaterniond ori;
      ori.x()=msg->orientation.x;
      ori.y()=msg->orientation.y;
      ori.z()=msg->orientation.z;
      ori.w()=msg->orientation.w;

      movePosition(pos,ori);
    });
  }

  virtual void movePosition(const Eigen::Vector3d& targetPosition, const Eigen::Quaterniond& targetOrientation) = 0;

};

}
