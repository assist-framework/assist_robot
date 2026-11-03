#pragma once

#include <assist/robot/ur/UrRobotShared.h>

#include <memory>
#include <thread>
#include <utility>

namespace assist::robot::ur {

/*!
* \brief Dashboard server of the robot, in its own thread: reads the state every second (UrRobotShared::Status) and
* sends the commands queued by the Robot tab. Never moves the robot by itself.
*/
class UrDashboard {
public:
    explicit UrDashboard(std::shared_ptr<UrRobotShared> shared) : m_shared(std::move(shared)) {}
    ~UrDashboard() { requestStop(); join(); }

    void start() { if (!m_thread.joinable()) m_thread = std::thread(&UrDashboard::run, this); }

    void requestStop() {
        {
            std::lock_guard<std::mutex> lock(m_shared->mutex());
            m_stop = true;
        }
        m_shared->notify();
    }

    void join() { if (m_thread.joinable()) m_thread.join(); }

private:
    void run();
    void execute(UrRobotShared::Command command, const UrRobotShared::Status & config);

    std::shared_ptr<UrRobotShared> m_shared;
    std::thread m_thread;
    bool m_stop = false;     // read under the mutex of m_shared
};

} // namespace assist::robot::ur
