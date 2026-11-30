#pragma once

#include <assist/robot/ur/UrKinematics.h>

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <iostream>
#include <string>
#include <vector>

namespace assist::robot::ur {

/*!
* \brief Recording of a following, to compare the IK of Assist and the IK of the robot (MODE_POSE)
*
* The cycles are kept in memory (no allocation while recording, up to MAX_CYCLES) and written in a CSV file of the home
* directory at the end of the following.
*/
class UrFollowRecorder {
public:
    static constexpr size_t MAX_CYCLES = 300000;   // 10 minutes at 500 Hz

    struct Cycle {
        Pose command, tool;
        Joints q;
        int32_t robotMode, safetyMode;
        uint32_t runtimeState;
    };

    void start(bool robotIk) {
        m_robotIk = robotIk;
        m_cycles.clear();
        m_cycles.reserve(MAX_CYCLES);
        m_recording = true;
    }

    bool recording() const { return m_recording; }

    void add(const Cycle & cycle) {
        if (m_recording && m_cycles.size() < MAX_CYCLES) m_cycles.push_back(cycle);
    }

    void stop() {
        if (!m_recording) return;
        m_recording = false;

        const char * home = std::getenv("HOME");
        char date[32];
        const std::time_t now = std::time(nullptr);
        std::strftime(date, sizeof(date), "%Y%m%d_%H%M%S", std::localtime(&now));
        const std::string path = std::string(home ? home : ".") + "/ur_follow_" + (m_robotIk ? "pose_" : "ik_") + date + ".csv";

        std::FILE * f = std::fopen(path.c_str(), "w");
        if (!f) {
            std::cerr << "[UrRobot] Cannot write " << path << std::endl;
            return;
        }
        std::fprintf(f, "t,cx,cy,cz,cqx,cqy,cqz,cqw,x,y,z,qx,qy,qz,qw,q0,q1,q2,q3,q4,q5,robot_mode,safety_mode,runtime_state\n");
        for (size_t i = 0; i < m_cycles.size(); i++) {
            const Cycle & c = m_cycles[i];
            std::fprintf(f, "%.3f", i * PERIOD);
            const Pose * poses[2] = {&c.command, &c.tool};
            for (const Pose * p : poses) {
                for (unsigned k = 0; k < 3; k++) std::fprintf(f, ",%.4f", p->position[k]);
                for (unsigned k = 0; k < 4; k++) std::fprintf(f, ",%.7f", (double) p->orientation[k]);
            }
            for (unsigned k = 0; k < 6; k++) std::fprintf(f, ",%.6f", c.q[k]);
            std::fprintf(f, ",%d,%d,%u\n", (int) c.robotMode, (int) c.safetyMode, (unsigned) c.runtimeState);
        }
        std::fclose(f);
        std::cout << "[UrRobot] Following recorded: " << path << " (" << m_cycles.size() << " cycles)" << std::endl;
    }

private:
    std::vector<Cycle> m_cycles;
    bool m_recording = false;
    bool m_robotIk = false;
};

} // namespace assist::robot::ur
