#pragma once

#include <sofa/core/objectmodel/BaseObject.h>
#include <sofa/core/objectmodel/DataFileName.h>
#include <sofa/core/objectmodel/DataCallback.h>

namespace sofa::ros2_robot {

template<int SIZE>
class JointInterpolation : public core::objectmodel::BaseObject {
public:

    typedef sofa::type::Vec<SIZE,double> Joint;

    sofa::Data<unsigned> d_scheduler;
    sofa::Data<Joint> d_targetJoints;
    sofa::Data<Joint> d_angularVelocity;
    sofa::core::objectmodel::DataCallback c_joints;

    JointInterpolation()
    : d_scheduler(initData(&d_scheduler, "scheduler", "Scheduler"))
    , d_targetJoints(initData(&d_targetJoints, "joints", "Target Joints of the robot"))
    , d_angularVelocity(initData(&d_angularVelocity, Joint(0.1), "angularVelocity", "Angular velocity of the robot")) {
        c_joints.addInput(&d_scheduler);
        c_joints.addCallback([=]() { setJoints(); });
    }

    void setJoints() {
        for (unsigned i=0;i<SIZE;i++) {
            if (m_actualJoints[i]<d_targetJoints.getValue()[i]) {
                if (d_targetJoints.getValue()[i] - m_actualJoints[i] < d_angularVelocity.getValue()[i]) m_actualJoints[i] = d_targetJoints.getValue()[i];
                else m_actualJoints[i]+=d_angularVelocity.getValue()[i];
            } else {
                if (m_actualJoints[i] - d_targetJoints.getValue()[i]< d_angularVelocity.getValue()[i]) m_actualJoints[i] = d_targetJoints.getValue()[i];
                else m_actualJoints[i]-=d_angularVelocity.getValue()[i];
            }
        }
    }

private:
    Joint m_actualJoints;
};

}
