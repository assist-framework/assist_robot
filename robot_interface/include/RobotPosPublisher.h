#pragma once

#include <RobotNode.h>
#include <geometry_msgs/msg/pose.hpp>
#include <Rigid.h>
#include <string>

namespace robot {

class RobotPosPublisher : public Publisher {
public:

  rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr p_robot_pose_pub;

  RobotPosPublisher(RobotNode * node) {
    std::string topic_output_pos = node->get_name() + std::string("___output_pos");//rclcpp::expand_topic_or_service_name("input/joints", get_name(), get_namespace())
    p_robot_pose_pub   = node->create_publisher<geometry_msgs::msg::Pose>(topic_output_pos.c_str(), 1);

    node->addPublisher(this);
  }

  void publish() override {
    geometry_msgs::msg::Pose msgPos;

    Rigid eefector = getPosition();
    Eigen::Vector3d pos = eefector.center;
    Eigen::Quaterniond quat = eefector.orientation;

    msgPos.position.x=pos[0];
    msgPos.position.y=pos[1];
    msgPos.position.z=pos[2];

    msgPos.orientation.x=quat.x();
    msgPos.orientation.y=quat.y();
    msgPos.orientation.z=quat.z();
    msgPos.orientation.w=quat.w();

    p_robot_pose_pub->publish(msgPos);
  }

  virtual Rigid getPosition() = 0;
};

}
