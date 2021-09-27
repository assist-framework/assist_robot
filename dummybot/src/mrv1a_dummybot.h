#pragma once

#include <RobotNode.h>
#include <mrv1a.h>

namespace robot {

class MRV1A_dummybot : public RobotNode<MRVA1Model> {
public:

  MRV1A_dummybot(const rclcpp::NodeOptions &options) : RobotNode("MRV1A_dummybot", options) {
    m_actualJoint.resize(MRVA1Model::size);
  }

  void movePosition(const Eigen::Vector3d& targetPosition, const Eigen::Quaterniond& targetOrientation) override {
      std::vector<bool> targetDof(6,true);
      std::vector<bool> targetJoint(6,true);
      m_actualJoint = iterativeInverseModel(targetPosition,targetOrientation,m_actualJoint,targetDof,targetJoint);
  }

  void moveJoint(const Joint & joint) override {
      m_actualJoint = joint;
  }

  const Joint & getJoint() override {
      return m_actualJoint;
  }

private:
  Joint m_actualJoint;
};

}
