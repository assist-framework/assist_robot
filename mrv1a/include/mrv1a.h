#pragma once

#include <BaseRobot.h>

namespace robot {

class MRV1A : public BaseRobot {
public:

  MRV1A(const rclcpp::NodeOptions &options) : BaseRobot(options) {
      m_joints.resize(6);
  }

  Eigen::VectorXd getJoint() override {
    Eigen::VectorXd q;
    q.resize(6);
    for (unsigned i=0;i<6;i++) q[i]=m_joints[i];
    return q;
  }

  Eigen::Vector3d getPosition() {
    return m_position;
  }

  Eigen::Quaterniond getOrientation() {
    return m_orientation;
  }

protected:
  Eigen::VectorXd m_joints;
  Eigen::Vector3d m_position;
  Eigen::Quaterniond m_orientation;
};

}
