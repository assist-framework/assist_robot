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
    sofa::Data<Joint> d_targetJoints;
    sofa::Data<unsigned> d_filter;
    sofa::Data<Joint> d_outJoints;
    sofa::core::objectmodel::DataCallback c_joints;

    JointInterpolation()
    : d_scheduler(initData(&d_scheduler, "scheduler", "Scheduler"))
    , d_targetJoints(initData(&d_targetJoints, "target", "Target Joints"))
    , d_filter(initData(&d_filter, (unsigned) 10, "filter", "Filter steps"))
    , d_outJoints(initData(&d_outJoints, "out", "Output Joints of the robot")){
        c_joints.addInput(&d_scheduler);
        c_joints.addCallback([=]() { setJoints(); });
        m_ptr=0;
    }

    void setJoints() {
        m_oldJoints.resize(d_filter.getValue(),d_targetJoints.getValue());


        m_oldJoints[m_ptr] = d_targetJoints.getValue();
        m_ptr++;
        if (m_ptr>=m_oldJoints.size()) m_ptr=0;



        Joint & out = *d_outJoints.beginEdit();

        for (unsigned i=0;i<SIZE;i++) {
            out[i]=0;
            for (unsigned j=0;j<m_oldJoints.size();j++) {
                out[i]+=m_oldJoints[j][i];
            }
            out[i]*=1.0/(double)m_oldJoints.size();
        }

        d_outJoints.endEdit();
    }

private:
    std::vector<Joint> m_oldJoints;
    unsigned m_ptr;
};

}
