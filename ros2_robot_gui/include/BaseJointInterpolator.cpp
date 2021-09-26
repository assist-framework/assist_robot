#include <BaseJointInterpolator.h>
#include <BaseRobot.h>
#include <jointInterpolator/DefaultJointInterpolator.h>

namespace robot {

void BaseJointInterpolator::moveRobot(Eigen::VectorXd joint) {
  m_robot->moveJoint(joint);
}

std::shared_ptr<BaseJointInterpolator> BaseJointInterpolator::createDefault() {
  return std::shared_ptr<BaseJointInterpolator>(new DefaultJointInterpolator());
}

}
