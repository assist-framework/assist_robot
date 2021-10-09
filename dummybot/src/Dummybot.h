#pragma once

#include <RobotNode.h>
#include <RobotJointPublisher.h>
#include <RobotPosPublisher.h>
#include <RobotJointSuscripter.h>
#include <RobotPosSuscripter.h>
#include <mrv1a_model.h>

namespace robot {

class Dummybot : public RobotNode, public RobotJointPublisher, public RobotPosPublisher, public RobotJointSuscripter, public RobotPosSuscripter {
public:

  Dummybot(const rclcpp::NodeOptions &options)
  : RobotNode("Dummybot", MRV1A::getModel(), options)
  , RobotJointPublisher(this)
  , RobotPosPublisher(this)
  , RobotJointSuscripter(this)
  , RobotPosSuscripter(this) {
      m_actualJoint.resize(m_model->getSize());
  }

  void movePosition(const Eigen::Vector3d& targetPosition, const Eigen::Quaterniond& targetOrientation) override {
      RobotInterface::TargetDof targetDof(6,true);
      RobotInterface::JointDof jointDof(6,true);

      unsigned maxIt = 100;
      this->get_parameter("maxIteration", maxIt);

      double translationError = 0.001;
      this->get_parameter("epsilon", translationError);

      double rotationError = 0.0001;
      this->get_parameter("rotationError", rotationError);

      double dx = 0.001;
      this->get_parameter("dx", dx);

      RobotInterface::Joint toMove = RobotInterface::iterativeInverseModel(maxIt,translationError,rotationError,dx,
                                                                           targetPosition,targetOrientation,
                                                                           m_model,m_actualJoint,
                                                                           targetDof,jointDof);

      moveJoint(toMove);
  }

  void moveJoint(const RobotInterface::Joint & joint) override {
      m_actualJoint = joint;
  }

  const RobotInterface::Joint & getJoint() override {
      return m_actualJoint;
  }

  Rigid getPosition() override {
      return RobotInterface::directModel(this->m_model,getJoint());
  }

private:
  RobotInterface::Joint m_actualJoint;
};

}
