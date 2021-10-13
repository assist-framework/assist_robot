#pragma once

#include <RobotNode.h>
#include <geometry_msgs/msg/pose.hpp>
#include <Rigid.h>
#include <string>

namespace robot {

class RobotPosPublisher : public Publisher {
public:

  rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr p_robot_pose_pub;

  RobotPosPublisher(RobotNode * node)
  : m_node(node) {
    std::string topic_name = node->get_name() + std::string("/output/pos");
//                             rclcpp::expand_topic_or_service_name("output/pos", node->get_name(), node->get_namespace());

    p_robot_pose_pub = node->create_publisher<geometry_msgs::msg::Pose>(topic_name.c_str(), 1);

    node->addPublisher(this);
  }

  void publish() override {
    geometry_msgs::msg::Pose msgPos;

    Rigid eefector = getPosition();
    Eigen::Vector3d pos = eefector.center;
    Eigen::Quaterniond quat = eefector.orientation;

    msgPos.position.x=pos[0] * m_node->getScale();
    msgPos.position.y=pos[1] * m_node->getScale();
    msgPos.position.z=pos[2] * m_node->getScale();

    msgPos.orientation.x=quat.x();
    msgPos.orientation.y=quat.y();
    msgPos.orientation.z=quat.z();
    msgPos.orientation.w=quat.w();

    p_robot_pose_pub->publish(msgPos);
  }

  virtual Rigid getPosition() = 0;

private:
    RobotNode * m_node;
};

}
