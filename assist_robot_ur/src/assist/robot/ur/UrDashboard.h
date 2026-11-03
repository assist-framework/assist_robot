#pragma once

#include <assist/robot/ur/UrRobotShared.h>

#include <ur_client_library/ur/dashboard_client.h>

#include <chrono>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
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
    // answer of the robot without the "Xxx: " prefix
    static std::string after(const std::string & answer, const std::string & prefix) {
        const auto p = answer.find(prefix);
        return p == std::string::npos ? answer : answer.substr(p + prefix.size());
    }

    // dashboard thread: reads the state every second and sends the commands of the Robot tab
    void run() {
        static constexpr int POLL_PERIOD_MS = 1000;
        std::unique_ptr<urcl::DashboardClient> poll;   // persistent connection used to read the state
        std::string pollIp;
        bool pollRemote = false;

        while (true) {
            m_shared->wait(std::chrono::milliseconds(POLL_PERIOD_MS), m_stop);
            {
                std::lock_guard<std::mutex> lock(m_shared->mutex());
                if (m_stop) break;
            }

            const auto config = m_shared->status();
            if (!config.blockActive) {
                poll.reset();
                m_shared->updateStatus([](UrRobotShared::Status & s) { s.reachable = false; s.busy = false; });
                continue;
            }

            UrRobotShared::Command command;
            while (m_shared->popCommand(command)) execute(command, config);

            if (poll && pollIp != config.robotIp) poll.reset();

            try {
                if (!poll) {
                    poll = std::make_unique<urcl::DashboardClient>(config.robotIp);
                    if (!poll->connect(1, std::chrono::seconds(1))) throw std::runtime_error("no answer");
                    pollIp = config.robotIp;
                }
                const bool remote = poll->sendAndReceive("is in remote control").find("true") != std::string::npos;
                if (remote != pollRemote) {
                    // the robot only takes the change of control mode into account on a new connection
                    pollRemote = remote;
                    poll.reset();
                    m_shared->updateStatus([&](UrRobotShared::Status & s) { s.remoteControl = remote; });
                    m_shared->notify();
                    continue;
                }
                const std::string mode = after(poll->sendAndReceive("robotmode"), ": ");
                const std::string safety = after(poll->sendAndReceive("safetystatus"), ": ");
                const std::string state = poll->sendAndReceive("programState");
                const std::string loaded = poll->sendAndReceive("get loaded program");
                if (mode.empty()) throw std::runtime_error("empty answer");

                m_shared->updateStatus([&](UrRobotShared::Status & s) {
                    s.reachable = true;
                    s.remoteControl = remote;
                    s.robotMode = mode;
                    s.safetyStatus = safety;
                    s.programState = state.substr(0, state.find(' '));
                    s.loadedProgram = after(loaded, ": ");
                });
            } catch (const std::exception & e) {
                if (config.reachable) std::cerr << "[UrRobot] Dashboard of " << config.robotIp << " unreachable (" << e.what() << ")" << std::endl;
                poll.reset();
                m_shared->updateStatus([](UrRobotShared::Status & s) { s.reachable = false; });
            }
        }
    }
    // dashboard thread: one connection per command
    void execute(UrRobotShared::Command command, const UrRobotShared::Status & config) {
        using C = UrRobotShared::Command;
        static constexpr double POWER_ON_TIMEOUT = 20.0;   // s
        bool ok = false;
        std::string answer;
        std::cout << "[UrRobot] " << UrRobotShared::name(command) << std::endl;

        try {
            urcl::DashboardClient client(config.robotIp);
            if (!client.connect(1, std::chrono::seconds(1))) throw std::runtime_error("cannot connect to the dashboard server");

            auto play = [&]() {
                if (!config.programFile.empty() && config.loadedProgram.find(config.programFile) == std::string::npos) {
                    auto r = client.commandLoadProgramWithResponse(config.programFile);
                    if (!r.ok) return r;
                }
                return client.commandPlayWithResponse();
            };

            urcl::DashboardResponse r;
            switch (command) {
                case C::PowerOn:
                    r = client.commandPowerOnWithResponse(std::chrono::duration<double>(POWER_ON_TIMEOUT));
                    if (r.ok) r = client.commandBrakeReleaseWithResponse();
                    break;
                case C::PowerOff: r = client.commandPowerOffWithResponse(); break;
                case C::Play: r = play(); break;
                case C::Stop: r = client.commandStopWithResponse(); break;
                case C::Restart:
                    r = client.commandStopWithResponse();
                    if (r.ok) {
                        std::this_thread::sleep_for(std::chrono::milliseconds(500));
                        r = play();
                    }
                    break;
                case C::UnlockProtectiveStop: r = client.commandUnlockProtectiveStopWithResponse(); break;
                case C::CloseSafetyPopup: r = client.commandCloseSafetyPopupWithResponse(); break;
            }
            ok = r.ok;
            answer = r.message;
            client.disconnect();
        } catch (const std::exception & e) {
            answer = e.what();
        }

        std::cout << "[UrRobot] " << UrRobotShared::name(command) << (ok ? " done: " : " FAILED: ") << answer << std::endl;
        m_shared->updateStatus([&](UrRobotShared::Status & s) {
            s.busy = false;
            s.lastSucceeded = ok;
            s.lastAnswer = answer;
        });
    }

    std::shared_ptr<UrRobotShared> m_shared;
    std::thread m_thread;
    bool m_stop = false;     // read under the mutex of m_shared
};

} // namespace assist::robot::ur
