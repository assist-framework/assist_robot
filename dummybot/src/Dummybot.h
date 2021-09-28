#pragma once

#include <RobotNode.h>
#include <mrv1a.h>

namespace robot {

class Dummybot : public RobotNode<MRVA1Model> {
public:

    Dummybot(const rclcpp::NodeOptions &options) : RobotNode("Dummybot", options) {
        m_actualJoint.resize(MRVA1Model::size);
    }

  void movePosition(const Eigen::Vector3d& targetPosition, const Eigen::Quaterniond& targetOrientation) override {
      std::vector<bool> targetDof(6,true);
      std::vector<bool> targetJoint(6,true);
      Joint toMove = iterativeInverseModel(targetPosition,targetOrientation,m_actualJoint,targetDof,targetJoint);
      moveJoint(toMove);
  }

  void moveJoint(const Joint & joint) override {
      m_actualJoint = joint;
  }

  const Joint & getJoint() override {
      return m_actualJoint;
  }

  virtual Rigid getPosition() {
      return directModel(getJoint());
  }

private:
  Joint m_actualJoint;
};

}
