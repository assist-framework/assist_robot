#pragma once

#include <RobotNode.h>
#include <RobotJointPublisher.h>
#include <RobotPosPublisher.h>
#include <RobotJointSuscripter.h>
#include <RobotPosSuscripter.h>
#include <mrv1a.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <netinet/ip.h>
#include <arpa/inet.h>

#define VER_H7
typedef int SOCKET;
#define INVALID_SOCKET -1
#define SOCKET_ERROR   -1
#define WSADESCRIPTION_LEN  256
#define WSASYS_STATUS_LEN  128
#define MAXBUFLEN 512
#define MXT_CMD_NULL 0 // Real-time external command invalid
#define MXT_CMD_MOVE 1 // Real-time external command valid
#define MXT_CMD_END 255 // Real-time external command end
//////////// Command or monitor data type ///
#define MXT_TYP_NULL 0 // No data
// For the command and monitor ////////////////////
#define MXT_TYP_POSE 1 // XYZ data
#define MXT_TYP_JOINT 2 // Joint data
#define MXT_TYP_PULSE 3 // pulse data
///////////// For position related monitor ///
#define MXT_TYP_FPOSE 4  // XYZ data (after filter process)
#define MXT_TYP_FJOINT 5 // Joint data (after filter process)
#define MXT_TYP_FPULSE 6 // Pulse data (after filter process)
#define MXT_TYP_FB_POSE 7 // XYZ data (Encoder feedback value) <H7A>
#define MXT_TYP_FB_JOINT 8 // Joint data (Encoder feedback value) <H7A>
#define MXT_TYP_FB_PULSE 9 // Pulse data (Encoder feedback value)  <H7A>

// For current related monitors ////////////////////
#define MXT_TYP_CMDCUR 10 // Electric current command <H7A>
#define MXT_TYP_FBKCUR 11 // Electric current feedback  <H7A>

#define MXT_IO_NULL 0 // No data
#define MXT_IO_OUT 1 // Output signal
#define MXT_IO_IN 2 // Input signal
//#define epsi 1e-5

#define NO_FLAGS_SET 0

//#define NBJOINTS 6

typedef struct{
    float j1; // J1 axis angle (radian)
    float j2; // J2 axis angle (radian)
    float j3; // J3 axis angle (radian)
    float j4; // J4 axis angle (radian)
    float j5; // J5 axis angle (radian)
    float j6; // J6 axis angle (radian)
    float j7; // Additional axis 1 (J7 axis angle) (radian)
    float j8; // Additional axis 2 (J8 axis angle) (radian)
} JOINT;
/*************************************************************************/
/*XYZ coordinate system (Set unused axis to 0)*/
/*Refer to the instruction manual enclosed*/
/*with each robot for details on each element.*/
/*************************************************************************/
typedef struct{
    float x; // X axis coordinate value (mm)
    float y; // Y axis coordinate value (mm)
    float z; // Z axis coordinate value (mm)
    float a; // A axis coordinate value (radian)
    float b; // B axis coordinate value (radian)
    float c; // C axis coordinate value (radian)
    float l1; // Additional axis 1 (mm or radian)
    float l2; // Additional axis 2 (mm or radian)
} WORLD;

typedef struct{
    WORLD w;
    unsigned int sflg1; // Structural flag 1
    unsigned int sflg2; // Structural flag 2
} POSE;

/*************************************************************************/
/*Pulse coordinate system (Set unused axis to 0)*/
/*These coordinates express each joint*/
/*with a motor pulse value.*/
/*************************************************************************/
typedef struct{
    long p1; // Motor 1 axis
    long p2; // Motor 2 axis
    long p3 ; //Motor 3 axis
    long p4 ; //Motor 4 axis
    long p5 ; //Motor 5 axis
    long p6 ; //Motor 6 axis
    long p7 ; //Additional axis 1 (Motor 7 axis)
    long p8 ; //Additional axis 2 (Motor 8 axis)
} PULSE;

typedef unsigned long DWORD;
typedef unsigned short WORD;
typedef unsigned int UNINT32;

typedef struct WSAData {
    WORD           wVersion;
    WORD           wHighVersion;
    char           szDescription[WSADESCRIPTION_LEN+1];
    char           szSystemStatus[WSASYS_STATUS_LEN+1];
    unsigned short iMaxSockets;
    unsigned short iMaxUdpDg;
    //char FAR       *lpVendorInfo;
} WSADATA, *LPWSADATA;

/************************************************************/
/* Real-time function communication data packet */
/************************************************************/
typedef struct enet_rtcmd_str {
    unsigned short Command; // Command
    unsigned short SendType; // Command data type designation
    unsigned short RecvType; // Monitor data type designation
    unsigned short reserve; // Reserved

    union rtdata { // Command data
        POSE pos;         // XYZ type [mm/rad]
        JOINT jnt;        // Joint type [rad]
        PULSE pls;        // Pulse type [pls]
        long lng1[8];     // Integer type [% / non-unit]
    } dat;

    unsigned short SendIOType; // Send input/output signal data designation
    unsigned short RecvIOType; // Return input/output signal data designation
    unsigned short BitTop;  // Head bit No.
    unsigned short BitMask; // Transmission bit mask pattern designation (0x0001-0xffff)
    unsigned short IoData; // Input/output signal data (0x0000-0xffff)
    unsigned short TCount; // Timeout time counter value
    unsigned long  CCount; // Transmission data counter value

#ifdef VER_H7
    unsigned short RecvType1; // Reply data-type specification 1 .
    unsigned short reserve1;  // Reserved 1
    union rtdata1 { // Monitor data 1 .
        POSE pos1; // XYZ type [mm/rad] .
        JOINT jnt1; // JOINT type [mm/rad] .
        PULSE pls1; // PULSE type [mm/rad] .
        long lng1[8]; // Integer type [% / non-unit] .
    } dat1;

    unsigned short RecvType2; // Reply data-type specification 2 .
    unsigned short reserve2; // Reserved 2
    union rtdata2 { // Monitor data 2 .
        POSE pos2; // XYZ type [mm/rad] .
        JOINT jnt2; // JOINT type [mm/rad] .
        PULSE pls2; // PULSE type [mm/rad] or Integer type [% / non-unit].
        long lng2[8]; // Integer type [% / non-unit] .
    } dat2;

    unsigned short RecvType3; // Reply data-type specification 3 .
    unsigned short reserve3; // Reserved 3
    union rtdata3 { // Monitor data 3 .
        POSE pos3; // XYZ type [mm/rad] .
        JOINT jnt3; // JOINT type [mm/rad] .
        PULSE pls3; // PULSE type [mm/rad] or Integer type [% / non-unit].
        long lng3[8]; // Integer type [% / non-unit] .
    } dat3;
#endif

} MXTCMD;

namespace robot {

class MRV1A_driver : public RobotNode, public RobotJointPublisher, public RobotPosPublisher, public RobotJointSuscripter, public RobotPosSuscripter {
public:

    MRV1A_driver(const rclcpp::NodeOptions &options)
    : RobotNode("MRV1A_driver", MRV1AModel::getModel(), options)
    , RobotJointPublisher(this)
    , RobotPosPublisher(this)
    , RobotJointSuscripter(this)
    , RobotPosSuscripter(this) {
        this->declare_parameter<int>("port", 10000);
        this->declare_parameter<std::string>("ip_address", "192.168.122.200");

        m_actualJoints.resize(6);
        m_targetJoints.resize(6);

        init_connection();

        m_update_timer = create_wall_timer(30ms,std::bind(&MRV1A_driver::send_robot,this));
    }

    void init_connection() {
        std::string p_ip = get_parameter("ip_address").as_string();
        int p_port = get_parameter("port").get_value<int>();

        //DATA
//        IOSendType = MXT_IO_NULL;
//        IORecvType = MXT_IO_IN;
//        IOBitMask=0xffff;
//        IOBitData=0;
//        IOBitTop = 16;
        //IOBitMask = IOBitData = 65535;
        counter = 0;

        // IP address, port, etc., setting
        memset(&destSockAddr, 0, sizeof(destSockAddr));
        in_addr_t destAddr=inet_addr(p_ip.c_str());
        memcpy(&destSockAddr.sin_addr, &destAddr, sizeof(destAddr));
        unsigned short port=p_port;
        destSockAddr.sin_port=htons(port);
        destSockAddr.sin_family=AF_INET;

        // Socket creation
        destSocket=socket(AF_INET, SOCK_DGRAM, 0);
        if (destSocket == INVALID_SOCKET) {
            std::cerr << "ERROR: socket unsuccessful" << std::endl;
            return ;
        }

        struct timeval tv;
        tv.tv_sec = 0;
        tv.tv_usec = 100000;
        if (int err = setsockopt(destSocket, SOL_SOCKET, SO_RCVTIMEO,(char*)&tv,sizeof(tv))) {
            std::cerr << "ERROR: setsockopt unsuccessful " << err << std::endl;
            return ;
        }


        counter++;  // Count up only when communication is successful

        memset(&MXTsend, 0, sizeof(MXTsend));

        MXTsend.Command = MXT_CMD_NULL;
        MXTsend.SendType = MXT_TYP_NULL;
        MXTsend.RecvType = MXT_TYP_JOINT;

        MXTsend.SendIOType = MXT_IO_NULL;
        MXTsend.RecvIOType = MXT_IO_NULL;

        MXTsend.CCount = counter;

        int status=sendto(destSocket, (char*) &MXTsend, sizeof(MXTCMD), NO_FLAGS_SET, (struct sockaddr *) &destSockAddr, sizeof(destSockAddr));
        if (status != sizeof(MXTCMD)) {
            std::cerr<<"ERROR: sendto unsuccessful in first send; Robot" <<std::endl;
            return ;
        }
        status=recvfrom(destSocket, (char *) &MXTrecv, MAXBUFLEN, NO_FLAGS_SET, NULL ,NULL);
        if (status == SOCKET_ERROR) {
            std::cerr<<"ERROR: recvfrom unsuccessful in first recv; Robot"<<std::endl;
            return ;
        }

        m_actualJoints.resize(6);
        m_actualJoints[0]=MXTrecv.dat.jnt.j1;
        m_actualJoints[1]=MXTrecv.dat.jnt.j2;
        m_actualJoints[2]=MXTrecv.dat.jnt.j3;
        m_actualJoints[3]=MXTrecv.dat.jnt.j4;
        m_actualJoints[4]=MXTrecv.dat.jnt.j5;
        m_actualJoints[5]=MXTrecv.dat.jnt.j6;
        m_targetJoints = m_actualJoints;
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
                                                                             getModel(),getJoints(),
                                                                             targetDof,jointDof);

        moveJoint(toMove);
    }

    void moveJoint(const RobotInterface::Joint & joint) override {
        m_targetJoints = joint;
    }

    const RobotInterface::Joint getJoints() override {
        return m_actualJoints;
    }

    virtual Rigid getPosition() override {
        return RobotInterface::directModel(getModel(),getJoints());
    }


    void send_robot(){
//        double norm = sqrt((m_actualJoints[0] - m_targetJoints[0])*(m_actualJoints[0] - m_targetJoints[0]) +
//                           (m_actualJoints[1] - m_targetJoints[1])*(m_actualJoints[1] - m_targetJoints[1]) +
//                           (m_actualJoints[2] - m_targetJoints[2])*(m_actualJoints[2] - m_targetJoints[2]) +
//                           (m_actualJoints[3] - m_targetJoints[3])*(m_actualJoints[3] - m_targetJoints[3]) +
//                           (m_actualJoints[4] - m_targetJoints[4])*(m_actualJoints[4] - m_targetJoints[4]) +
//                           (m_actualJoints[5] - m_targetJoints[5])*(m_actualJoints[5] - m_targetJoints[5]));

//        if (norm < 0.001) return;

////        if (! transmissionJoints(m_targetJoints)) init_connection();

//        std::cout << "NORM=" << norm << std::endl;
//        std::cout << "ACTUAL=" << m_actualJoints.transpose() << std::endl;
//        std::cout << "TARGET=" << m_targetJoints.transpose() << std::endl;
        transmissionJoints(m_targetJoints);
//        m_targetJoints = m_actualJoints;
//        m_actualJoints = m_targetJoints;
    }

    ///
    /// \brief MRV1ARobotDriver::transmissionData
    ///second and following data transmission to the robot
    ///
    bool transmissionJoints(const RobotInterface::Joint & target) {
        counter++;  // Count up only when communication is successful

        memset(&MXTsend, 0, sizeof(MXTsend));

        // Second and following times
        MXTsend.Command = MXT_CMD_MOVE;

        MXTsend.SendType = MXT_TYP_JOINT;
        MXTsend.RecvType = MXT_TYP_JOINT;

        //std::cout << "SEND JOINT " << m_actualAngles << std::endl;
        MXTsend.dat.jnt.j1 = (float)target[0];
        MXTsend.dat.jnt.j2 = (float)target[1];
        MXTsend.dat.jnt.j3 = (float)target[2];
        MXTsend.dat.jnt.j4 = (float)target[3];
        MXTsend.dat.jnt.j5 = (float)target[4];
        MXTsend.dat.jnt.j6 = (float)target[5];

        MXTsend.SendIOType = MXT_IO_NULL;
        MXTsend.RecvIOType = MXT_IO_IN;
        MXTsend.BitTop = 16;
        MXTsend.BitMask = 0xffff;
        MXTsend.IoData = 0;
        MXTsend.CCount = counter;

        int status=sendto(destSocket, (char *) &MXTsend, sizeof(MXTCMD), NO_FLAGS_SET, (struct sockaddr *) &destSockAddr, sizeof(destSockAddr));
        if (status != sizeof(MXTCMD)) {
            std::cerr<<"ERROR: sendto unsuccessful" <<std::endl;
            return false;
        }

        memset(&MXTrecv, 0, sizeof(MXTrecv));
        status=recvfrom(destSocket, (char *) &MXTrecv, MAXBUFLEN, NO_FLAGS_SET, NULL ,NULL);

        if (status == SOCKET_ERROR) {
            std::cerr<<"ERROR: recvfrom unsuccessful"<<std::endl;
            return false;
        }

        m_actualJoints[0]=MXTrecv.dat.jnt.j1;
        m_actualJoints[1]=MXTrecv.dat.jnt.j2;
        m_actualJoints[2]=MXTrecv.dat.jnt.j3;
        m_actualJoints[3]=MXTrecv.dat.jnt.j4;
        m_actualJoints[4]=MXTrecv.dat.jnt.j5;
        m_actualJoints[5]=MXTrecv.dat.jnt.j6;

        return true;
    }


    bool transmissionPos(float x,float y,float z, float rx, float ry, float rz){
        counter++;  // Count up only when communication is successful

        memset(&MXTsend, 0, sizeof(MXTsend));

        // Second and following times
        MXTsend.Command = MXT_CMD_MOVE;

        MXTsend.SendType = MXT_TYP_POSE;
        MXTsend.RecvType = MXT_TYP_JOINT;

        //printf("Control position \n");
        MXTsend.dat.pos.w.x = x;
        MXTsend.dat.pos.w.y = y;
        MXTsend.dat.pos.w.z = z;

        MXTsend.dat.pos.w.a = rx;
        MXTsend.dat.pos.w.b = ry;
        MXTsend.dat.pos.w.c = rz;
        MXTsend.dat.pos.w.l1 = m_pos.w.l1;
        MXTsend.dat.pos.w.l2 = m_pos.w.l1;
        MXTsend.dat.pos.sflg1 = m_pos.sflg1;
        MXTsend.dat.pos.sflg2 = m_pos.sflg2;

        MXTsend.SendIOType = MXT_IO_OUT;
        MXTsend.RecvIOType = MXT_IO_IN;
        MXTsend.BitTop = 16;
        MXTsend.BitMask = 0xffff;
        MXTsend.IoData = 0;
        MXTsend.CCount = counter;

        int status=sendto(destSocket, (char *) &MXTsend, sizeof(MXTCMD), NO_FLAGS_SET, (struct sockaddr *) &destSockAddr, sizeof(destSockAddr));
        if (status != sizeof(MXTCMD)) {
            std::cerr<<"ERROR: sendto unsuccessful" <<std::endl;
            return false;
        }

        memset(&MXTrecv, 0, sizeof(MXTrecv));
        status=recvfrom(destSocket, (char *) &MXTrecv, MAXBUFLEN, NO_FLAGS_SET, NULL ,NULL);

        if (status == SOCKET_ERROR) {
            std::cerr<<"ERROR: recvfrom unsuccessful"<<std::endl;
            return false;
        }

        m_actualJoints[0]=MXTrecv.dat.jnt.j1;
        m_actualJoints[1]=MXTrecv.dat.jnt.j2;
        m_actualJoints[2]=MXTrecv.dat.jnt.j3;
        m_actualJoints[3]=MXTrecv.dat.jnt.j4;
        m_actualJoints[4]=MXTrecv.dat.jnt.j5;
        m_actualJoints[5]=MXTrecv.dat.jnt.j6;

        return true;
    }


private:
    rclcpp::TimerBase::SharedPtr m_update_timer;

    RobotInterface::Joint m_actualJoints;
    RobotInterface::Joint m_targetJoints;

    sockaddr_in destSockAddr;
    SOCKET destSocket;
//    unsigned short IOSendType; // Send input/output signal data designation
//    unsigned short IORecvType; // Reply input/output signal data designation
//    unsigned int IOBitTop, IOBitMask,IOBitData;
    MXTCMD MXTsend, MXTrecv;
    unsigned long counter;
    POSE m_pos;

};

}
