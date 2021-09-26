#pragma once

#include <RobotNode.h>
#include <BaseMesh.h>
#include <mrv1a.h>

namespace robot {

class MRV1A_dummybot : public RobotNode {
public:

  MRV1A_dummybot(const rclcpp::NodeOptions &options) : RobotNode("MRV1A_dummybot", options) {
    m_actualJoint.resize(6);
  }

  virtual void movePosition(const Eigen::Vector3d& targetPosition, const Eigen::Quaterniond& targetOrientation) {}

  virtual void moveJoint(const Eigen::VectorXd & joint) {}

  virtual const Eigen::VectorXd & getJoint() {
      return m_actualJoint;
  }

  virtual double getTheta(unsigned i) { return MRVA1Denavit::Theta[i]; }

  virtual double getAlpha(unsigned i) { return MRVA1Denavit::Alpha[i]; }

  virtual double getOffset(unsigned i) { return MRVA1Denavit::Offset[i]; }

  virtual double getLength(unsigned i) { return MRVA1Denavit::Length[i]; }


  std::vector<std::shared_ptr<BaseMesh> > m_meshes;
  Eigen::VectorXd m_actualJoint;
};

}
