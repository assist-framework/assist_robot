#pragma once

#include <mrv1a.h>

namespace robot {

class MRV1A_driver : public MRV1A {
public:

  MRV1A_driver(const rclcpp::NodeOptions &options) : MRV1A(options) {
    this->declare_parameter<int>("port", 10000);
    this->declare_parameter<std::string>("ip_address", "192.168.122.200");

  }

  Eigen::VectorXd inverseModel(const Eigen::Vector3d & /*P*/, const Eigen::Quaterniond & /*R*/) override {
    std::cout << "move Pos" << std::endl;
    return Eigen::VectorXd();
  }

  void moveJoint(const Eigen::VectorXd & q) override {
    for (unsigned i=0;i<6;i++) m_actualJoints[i]=q[i];
  }

};

}
