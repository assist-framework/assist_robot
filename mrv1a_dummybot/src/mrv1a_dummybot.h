#pragma once

#include <mrv1a.h>

namespace robot {

class MRV1A_dummybot : public MRV1A {
public:

  MRV1A_dummybot(const rclcpp::NodeOptions &options) : MRV1A(options) {}

  Eigen::VectorXd inverseModel(const Eigen::Vector3d & /*P*/, const Eigen::Quaterniond & /*R*/) override {
    std::cout << "move Pos" << std::endl;
    return Eigen::VectorXd();
  }

  void moveJoint(const Eigen::VectorXd & /*q*/) override {
    std::cout << "move Joint" << std::endl;
  }

};

}
