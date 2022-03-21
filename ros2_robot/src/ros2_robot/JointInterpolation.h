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
    sofa::Data<Joint> d_inputJoints;
    sofa::Data<Joint> d_angularVelocity;
    sofa::Data<Joint> d_outJoints;
    sofa::core::objectmodel::DataCallback c_joints;

    JointInterpolation()
    : d_scheduler(initData(&d_scheduler, "scheduler", "Scheduler"))
    , d_inputJoints(initData(&d_inputJoints, "in", "Input Joints of the robot"))
    , d_angularVelocity(initData(&d_angularVelocity, Joint(0.1), "angularVelocity", "Angular velocity of the robot"))
    , d_outJoints(initData(&d_outJoints, "out", "Output Joints of the robot")){
        c_joints.addInput(&d_scheduler);
        c_joints.addCallback([=]() { setJoints(); });
    }

    void setJoints() {
        Joint & m_actualJoints = *d_outJoints.beginEdit();

        for (unsigned i=0;i<SIZE;i++) {
            if (m_actualJoints[i]<d_inputJoints.getValue()[i]) {
                if (d_inputJoints.getValue()[i] - m_actualJoints[i] < d_angularVelocity.getValue()[i]) m_actualJoints[i] = d_inputJoints.getValue()[i];
                else m_actualJoints[i]+=d_angularVelocity.getValue()[i];
            } else {
                if (m_actualJoints[i] - d_inputJoints.getValue()[i]< d_angularVelocity.getValue()[i]) m_actualJoints[i] = d_inputJoints.getValue()[i];
                else m_actualJoints[i]-=d_angularVelocity.getValue()[i];
            }
        }

        d_outJoints.endEdit();
    }

//private:
//    Joint m_actualJoints;
};

}
