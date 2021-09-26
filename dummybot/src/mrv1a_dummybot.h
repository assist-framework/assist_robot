#pragma once

#include <RobotNode.h>
#include <BaseMesh.h>
#include <mrv1a.h>

namespace robot {

class MRV1A_dummybot : public RobotNode<MRVA1Model> {
public:

  MRV1A_dummybot(const rclcpp::NodeOptions &options) : RobotNode("MRV1A_dummybot", options) {
    m_actualJoint.resize(MRVA1Model::size);
  }

  virtual void movePosition(const Eigen::Vector3d& targetPosition, const Eigen::Quaterniond& targetOrientation) {}

  virtual void moveJoint(const Joint & joint) {}

  virtual const Joint & getJoint() {
      return m_actualJoint;
  }

  std::vector<std::shared_ptr<BaseMesh> > m_meshes;
  Joint m_actualJoint;
};

}
