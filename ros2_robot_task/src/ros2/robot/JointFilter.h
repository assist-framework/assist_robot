//#pragma once
//
//#include <ros2/flow/BaseObject.h>
//#include <ros2/flow/data/DataFileName.h>
//#include <ros2/flow/data/DataCallback.h>
//
//namespace ros2::robot {
//
//template<int SIZE>
//class JointFilter : public flow::BaseObject {
//public:
//
//    typedef flow::Vec<SIZE,double> Joint;
//
//    Data<unsigned> d_scheduler;
//    Data<Joint> d_targetJoints;
//    Data<unsigned> d_filter;
//    Data<Joint> d_outJoints;
//    DataCallback c_joints;
//
//    JointFilter()
//    : d_scheduler(initData(&d_scheduler, "scheduler", "Scheduler"))
//    , d_targetJoints(initData(&d_targetJoints, "target", "Target Joints"))
//    , d_filter(initData(&d_filter, (unsigned) 10, "filter", "Filter steps"))
//    , d_outJoints(initData(&d_outJoints, "out", "Output Joints of the robot")){
//        d_outJoints.setOption(flow::DataOption::OUT);
//
//        c_joints.addInput(&d_scheduler);
//        c_joints.addCallback([=]() { setJoints(); });
//        m_ptr=0;
//    }
//
//    void setJoints() {
//        m_oldJoints.resize(d_filter.getValue(),d_targetJoints.getValue());
//
//        if (m_ptr>=m_oldJoints.size()) m_ptr=0;
//        m_oldJoints[m_ptr++] = d_targetJoints.getValue();
//
//        Joint & out = *d_outJoints.beginEdit();
//
//        out.clear();
//        for (unsigned j=0;j<m_oldJoints.size();j++) out+=m_oldJoints[j];
//        out*=1.0/(double)m_oldJoints.size();
//
//        d_outJoints.endEdit();
//    }
//
//private:
//    std::vector<Joint> m_oldJoints;
//    unsigned m_ptr;
//};
//
//}
