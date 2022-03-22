#pragma once

#include <sofa/core/objectmodel/BaseObject.h>
#include <sofa/core/objectmodel/DataFileName.h>
#include <sofa/core/objectmodel/DataCallback.h>

namespace sofa::robot {

template<int SIZE>
class JointInterpolation : public core::objectmodel::BaseObject {
public:

    typedef sofa::type::Vec<SIZE,double> Joint;

    sofa::Data<unsigned> d_scheduler;
    sofa::Data<Joint> d_currentJoints;
    sofa::Data<Joint> d_targetJoints;
    sofa::Data<Joint> d_angularVelocity;
    sofa::Data<Joint> d_outJoints;
    sofa::core::objectmodel::DataCallback c_joints;

    JointInterpolation()
    : d_scheduler(initData(&d_scheduler, "scheduler", "Scheduler"))
    , d_currentJoints(initData(&d_currentJoints, "current", "Current Joints of the robot"))
    , d_targetJoints(initData(&d_targetJoints, "target", "Target Joints"))
    , d_angularVelocity(initData(&d_angularVelocity, Joint(0.1), "angularVelocity", "Angular velocity of the robot"))
    , d_outJoints(initData(&d_outJoints, "out", "Output Joints of the robot")){
        c_joints.addInput(&d_scheduler);
        c_joints.addCallback([=]() { setJoints(); });
    }

    void setJoints() {
        const Joint current_joints = d_currentJoints.getValue();
        const Joint target_joints = d_targetJoints.getValue();
        const Joint vel = d_angularVelocity.getValue();

        Joint & out = *d_outJoints.beginEdit();

        for (unsigned i=0;i<SIZE;i++) {
            if (current_joints[i]<target_joints[i]) {

                if (current_joints[i] + fabs(vel[i]) >= target_joints[i]) out[i] = target_joints[i];
                else out[i] = current_joints[i] + fabs(vel[i]);
            } else {
                if (current_joints[i] - fabs(vel[i]) <= target_joints[i]) out[i] = target_joints[i];
                else out[i] = current_joints[i] - fabs(vel[i]);
            }
        }

        d_outJoints.endEdit();
    }

//private:
//    Joint m_actualJoints;
};

}
