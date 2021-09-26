#pragma once

#include <BaseJointInterpolator.h>
#include <BaseRobot.h>

namespace robot {

class DefaultJointInterpolator : public BaseJointInterpolator {
public:

//  void createParameters() {
//    this->declare_parameter<std::string>("jointInterpolator", "DefaultJointInterpolator");
//  }

  void createParameters() override {
    this->m_robot->declare_parameter<double>("maxJoint", 0.1);
  };

  void setTarget(Eigen::VectorXd joint) override {
    this->moveRobot(joint);
  }

};

}
