#pragma once

#include <RobotNode.h>

namespace robot {

class RobotPosSuscripter {
public:
  rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr r_target_pos_sub;

  RobotPosSuscripter(RobotNode * node) {
    std::string topic_name = node->get_name() + std::string("/input/pos");
//                             rclcpp::expand_topic_or_service_name("input/pos", node->get_name(), node->get_namespace());

    r_target_pos_sub = node->create_subscription<geometry_msgs::msg::Pose>(topic_name.c_str(), 1,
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
