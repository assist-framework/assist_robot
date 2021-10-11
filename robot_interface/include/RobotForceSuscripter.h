#pragma once

#include <RobotNode.h>
#include <geometry_msgs/msg/vector3.hpp>
#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>

namespace robot {

class RobotForceSuscripter {
public:
  rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr r_force_sub;

  RobotForceSuscripter(RobotNode * robot) {
    std::string topic_name = robot->get_name() + std::string("___input_force");//rclcpp::expand_topic_or_service_name("input/joints", get_name(), get_namespace())

    r_force_sub = robot->create_subscription<geometry_msgs::msg::Vector3>(topic_name.c_str(), 1,
    [=](const geometry_msgs::msg::Vector3::SharedPtr msg) {
      Eigen::Vector3d force;
      force[0] = msg->x;
      force[1] = msg->y;
      force[2] = msg->z;

      applyForce(force);
    });
  }

  virtual void applyForce(const Eigen::Vector3d & joint) = 0;

};

}
