#pragma once

#include <assist/core/model/links/Params.h>
#include <assist/core/type/RigidTypes.h>
#include <assist/core/type/Vec.h>
#include <assist/robot/ToolBox.h>

#include <array>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <iostream>
#include <memory>
#include <functional>
#include <mutex>
#include <string>

namespace assist::robot::ur {

/*!
* \brief Setting of a UrRobot, changed on its tabs: not a parameter of the block (no pin, not saved in the scene)
*/
template<class T>
struct Setting {
    T value;
    std::function<void()> onChange = nullptr;

    const T & getValue() const { return value; }
    void setValue(const T & v) {
        value = v;
        if (onChange) onChange();
    }
};

/*!
* \brief State of the robot read on the dashboard server, and commands waiting to be sent
*
* Shared between the UrRobot block (which polls the dashboard server and sends the commands in a background thread)
* and its Robot tab (plugin assist_robot_ur_imgui, which displays the state and queues the commands). The status and the commands are thread
* safe. The pointers to the parameters and outputs of the block are used only in the main thread, while `alive`.
*/
class UrRobotShared {
public:
    enum class Command { PowerOn, PowerOff, Play, Stop, Restart, UnlockProtectiveStop, CloseSafetyPopup };

    struct Status {
        bool blockActive = false;       // the UrRobot block is active
        bool reachable = false;         // the dashboard server answers
        bool remoteControl = false;     // robot in Remote Control mode
        std::string robotMode;          // POWER_OFF, IDLE, RUNNING...
        std::string safetyStatus;       // NORMAL, PROTECTIVE_STOP...
        std::string programState;       // PLAYING, STOPPED, PAUSED
        std::string loadedProgram;
        std::string programFile;        // program loaded by Play
        std::string robotIp;
        bool busy = false;
        std::string lastCommand;
        std::string lastAnswer;
        bool lastSucceeded = false;

        // measures (RTDE), robot base frame
        bool rtdeConnected = false;
        std::array<double, 6> q{};          // rad, base -> wrist 3
        Rigid tcp;                          // mm
        std::array<double, 6> wrench{};     // N, N.m
    };

    static const char * name(Command c) {
        switch (c) {
            case Command::PowerOn: return "power on";
            case Command::PowerOff: return "power off";
            case Command::Play: return "play";
            case Command::Stop: return "stop";
            case Command::Restart: return "restart";
            case Command::UnlockProtectiveStop: return "unlock protective stop";
            case Command::CloseSafetyPopup: return "close safety popup";
        }
        return "";
    }

    // main thread only, valid while alive (cleared by the destructor of UrRobot)
    bool alive = false;
    Setting<bool> * active = nullptr;

    Status status() const {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_status;
    }

    // panel: queues a command (refused if one is already waiting or running)
    bool request(Command c) {
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            if (m_status.busy || !m_status.blockActive) return false;
            m_queue.push_back(c);
            m_status.busy = true;
            m_status.lastCommand = name(c);
            m_status.lastAnswer = "sending...";
        }
        m_wakeup.notify_all();
        return true;
    }

    // block side
    template<class F>
    void updateStatus(F && f) {
        std::lock_guard<std::mutex> lock(m_mutex);
        f(m_status);
    }

    bool popCommand(Command & c) {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_queue.empty()) return false;
        c = m_queue.front();
        m_queue.pop_front();
        return true;
    }

    // waits for a command, a notification or the timeout
    void wait(std::chrono::milliseconds timeout, bool & stop) {
        std::unique_lock<std::mutex> lock(m_mutex);
        m_wakeup.wait_for(lock, timeout, [&] { return stop || m_notified || !m_queue.empty(); });
        m_notified = false;
    }

    void notify() {
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_notified = true;
        }
        m_wakeup.notify_all();
    }

    std::mutex & mutex() { return m_mutex; }

private:
    mutable std::mutex m_mutex;
    std::condition_variable m_wakeup;
    std::deque<Command> m_queue;
    bool m_notified = false;
    Status m_status;
};

} // namespace assist::robot::ur
