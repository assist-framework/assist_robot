#pragma once

#include <RobotNode.h>
#include <BaseMesh.h>

namespace robot {

const struct MRVA1Denavit {

    const double Theta[6] = {0.0, -M_PI / 2, M_PI / 2, 0.0, 0.0, 0.0};
    const double Offset[6] = {300.0, 0.0, 0.0, 160.0, 0.0, 72.0};
    const double Length[6] = {0.0, 250.0, -90.0, 0.0, 0.0, 0.0};
    const double Alpha[6] = {-M_PI / 2, 0.0, M_PI / 2, -M_PI / 2, M_PI / 2, 0.0};

    const double MinValues[6] = {-150.0 * M_PI / 180.0, -42.0 * M_PI / 180.0, 60.0 * M_PI / 180.0,
                                 -160.0 * M_PI / 180.0, -90.0 * M_PI / 180.0, -200.0 * M_PI / 180.0};
    const double MaxValues[6] = {150.0 * M_PI / 180.0, 80.0 * M_PI / 180.0, 155.0 * M_PI / 180.0,
                                 160.0 * M_PI / 180.0, 90.0 * M_PI / 180.0, 200.0 * M_PI / 180.0};



} MRV1;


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

  virtual double getTheta(unsigned i) { return MRV1.Theta[i]; }

  virtual double getAlpha(unsigned i) { return MRV1.Alpha[i]; }

  virtual double getOffset(unsigned i) { return MRV1.Offset[i]; }

  virtual double getLength(unsigned i) { return MRV1.Length[i]; }


  std::vector<std::shared_ptr<BaseMesh> > m_meshes;
  Eigen::VectorXd m_actualJoint;
};

}
