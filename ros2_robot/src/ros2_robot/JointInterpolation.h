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
    sofa::Data<Joint> d_filter;
    sofa::Data<Joint> d_outJoints;
    sofa::core::objectmodel::DataCallback c_joints;

    JointInterpolation()
    : d_scheduler(initData(&d_scheduler, "scheduler", "Scheduler",sofa::core::objectmodel::DataOption::IN))
    , d_currentJoints(initData(&d_currentJoints, "current", "Target Joints",sofa::core::objectmodel::DataOption::IN))
    , d_targetJoints(initData(&d_targetJoints, "target", "Target Joints",sofa::core::objectmodel::DataOption::IN))
    , d_filter(initData(&d_filter, Joint(0.01), "filter", "Filter steps",sofa::core::objectmodel::DataOption::IN))
    , d_outJoints(initData(&d_outJoints, "out", "Output Joints of the robot",sofa::core::objectmodel::DataOption::OUT)){
        c_joints.addInput(&d_scheduler);
        c_joints.addCallback([=]() { setJoints(); });
    }

    void setJoints() {
        Joint & out = *d_outJoints.beginEdit();

        for (unsigned i=0;i<SIZE;i++) {
            if (d_targetJoints.getValue()[i] < d_currentJoints.getValue()[i]) {
                if (d_currentJoints.getValue()[i] - d_filter.getValue()[i] < d_targetJoints.getValue()[i])
                    out[i] = d_targetJoints.getValue()[i];
                else
                    out[i] = d_currentJoints.getValue()[i] - d_filter.getValue()[i];
            } else {
                if (d_currentJoints.getValue()[i] + d_filter.getValue()[i] > d_targetJoints.getValue()[i])
                    out[i] = d_targetJoints.getValue()[i];
                else
                    out[i] = d_currentJoints.getValue()[i] + d_filter.getValue()[i];
            }
        }

        d_outJoints.endEdit();
    }

};

}
