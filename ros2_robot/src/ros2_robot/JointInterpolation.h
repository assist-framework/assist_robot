//#pragma once
//
//#include <ros2/flow/BaseObject.h>
//#include <ros2/flow/data/DataFileName.h>
//#include <ros2/flow/data/DataCallback.h>
//
//namespace ros2::flow {
//
//template<int SIZE>
//class JointInterpolation : public flow::BaseObject {
//public:
//
//    typedef flow::Vec<SIZE,double> Joint;
//
//    Data<unsigned> d_scheduler;
//    Data<Joint> d_currentJoints;
//    Data<Joint> d_targetJoints;
//    Data<Joint> d_maxdq;
//    Data<Joint> d_outJoints;
//    DataCallback c_joints;
//
//    JointInterpolation()
//    : d_scheduler(initData(&d_scheduler, "scheduler", "Scheduler"))
//    , d_currentJoints(initData(&d_currentJoints, "current", "Target Joints"))
//    , d_targetJoints(initData(&d_targetJoints, "target", "Target Joints"))
//    , d_maxdq(initData(&d_maxdq, Joint(0.01), "maxdq", "Max qd per step"))
//    , d_outJoints(initData(&d_outJoints, "out", "Output Joints of the robot")){
//        d_scheduler.setOption(flow::DataOption::IN);
//        d_currentJoints.setOption(flow::DataOption::IN);
//        d_targetJoints.setOption(flow::DataOption::IN);
//        d_maxdq.setOption(flow::DataOption::IN);
//        d_outJoints.setOption(flow::DataOption::OUT);
//
//        c_joints.addInput(&d_scheduler);
//        c_joints.addCallback([=]() { setJoints(); });
//    }
//
//    void setJoints() {
//        Joint & out = *d_outJoints.beginEdit();
//
//        for (unsigned i=0;i<SIZE;i++) {
//            if (d_targetJoints.getValue()[i] < d_currentJoints.getValue()[i]) {
//                if (d_currentJoints.getValue()[i] - d_maxdq.getValue()[i] < d_targetJoints.getValue()[i])
//                    out[i] = d_targetJoints.getValue()[i];
//                else
//                    out[i] = d_currentJoints.getValue()[i] - d_maxdq.getValue()[i];
//            } else {
//                if (d_currentJoints.getValue()[i] + d_maxdq.getValue()[i] > d_targetJoints.getValue()[i])
//                    out[i] = d_targetJoints.getValue()[i];
//                else
//                    out[i] = d_currentJoints.getValue()[i] + d_maxdq.getValue()[i];
//            }
//        }
//
//        d_outJoints.endEdit();
//    }
//
//};
//
//}
