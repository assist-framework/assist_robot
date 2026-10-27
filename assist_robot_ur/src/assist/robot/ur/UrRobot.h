#pragma once

#include <assist/core/model/nodes/SimpleTaskNode.h>
#include <assist/core/model/tasks/TaskInputs.h>
#include <assist/core/type/Vec.h>
#include <assist/core/type/RigidTypes.h>
#include <assist/robot/ToolBox.h>
#include <assist/robot/ur/UrRobotPanel.h>

#include <ur_client_library/rtde/rtde_client.h>
#include <ur_client_library/rtde/data_package.h>
#include <ur_client_library/comm/pipeline.h>
#include <ur_client_library/ur/dashboard_client.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace assist::robot::ur {

/*!
* \class UrRobot
* \brief State and management of a Universal Robots arm (ur_client_library), without ROS
*
* This block never moves the robot (see UrMove) and does not need the External Control program. It uses two
* connections, each in its own background thread:
* - RTDE (port 30004, up to 500 Hz): joints, tool pose, wrench, robot and safety modes;
* - dashboard server (port 29999, every second): control mode (local / Remote Control), program loaded and its
*   state, and the commands of the panel (power on and brakes, power off, play, stop, restart, unlock...).
* The `robotPanel` output is shown as a control panel by the plugin assist_robot_ur_imgui (UrRobotPanel relay).
* The robot accepts every command only in Remote Control mode; in local mode it only accepts stop and power off.
*
* The connection is handled by a background thread, so that Assist is never blocked by the network:
* - nothing happens while `active` is false;
* - when `active` is true, the thread connects to the robot and receives its state (up to 500 Hz);
* - if no data is received for `timeout` seconds, the connection is considered lost: `connected` becomes
*   false and the thread tries to reconnect every `reconnect_period` seconds.
* At each incoming signal (typically a RTScheduler), the outputs are updated with the latest state received.
*
* Units: joints in rad (order base -> wrist 3), tcpPose in mm in the base frame of the robot (the same
* frame as the UR3e models of assist_robot), wrench in N and N.m.
*/
class UrRobot : public core::SimpleTaskNode
              , public core::TaskInput_OnAnySignal
              , public core::TaskInput_OnTaskValidation {
public:
    Params<bool> p_active;
    Params<std::string> p_robotIp;
    Params<double> p_frequency;
    Params<double> p_timeout;
    Params<double> p_reconnectPeriod;
    Params<std::string> p_programFile;

    DataOut<RobotJoints> d_joints;
    DataOut<Rigid> d_tcpPose;
    DataOut<Vec6d> d_wrench;
    DataOut<int> d_robotMode;
    DataOut<int> d_safetyMode;
    DataOut<bool> d_programRunning;
    DataOut<bool> d_connected;
    DataOut<bool> d_remoteControl;
    DataOut<bool> d_powered;
    DataOut<bool> d_programPlaying;
    DataOut<UrRobotPanel> d_panel;

    UrRobot()
    : core::TaskInput_OnAnySignal("signal", "Updates the outputs with the latest state received from the robot")
    , p_active(_init(false, "active", "Connect to the robot (nothing happens while false)"))
    , p_robotIp(_init(std::string("10.0.10.101"), "robot_ip", "IP address of the robot controller"))
    , p_frequency(_init(500.0, "frequency", "RTDE frequency requested to the robot (Hz, 500 max for e-Series)"))
    , p_timeout(_init(0.1, "timeout", "Connection considered lost if no data is received for this duration (s)"))
    , p_reconnectPeriod(_init(2.0, "reconnect_period", "Delay between two connection attempts (s)"))
    , p_programFile(_init(std::string("external_control.urp"), "program_file", "Program loaded by Play (saved on the robot)"))
    , d_joints(_init("joints", "Joint positions (rad), from the base to wrist 3"))
    , d_tcpPose(_init("tcpPose", "Pose of the tool (mm) in the base frame of the robot"))
    , d_wrench(_init("wrench", "Force (N) and torque (N.m) measured at the tool [fx fy fz tx ty tz]"))
    , d_robotMode(_init(-1, "robotMode", "Robot mode (3 = power off, 5 = idle, 7 = running)"))
    , d_safetyMode(_init(-1, "safetyMode", "Safety mode (1 = normal)"))
    , d_programRunning(_init(false, "programRunning", "True if a program is running on the robot"))
    , d_connected(_init(false, "connected", "True if data is currently received from the robot"))
    , d_remoteControl(_init(false, "remoteControl", "Robot in Remote Control mode (dashboard)"))
    , d_powered(_init(false, "powered", "Arm powered and brakes released (dashboard robot mode RUNNING)"))
    , d_programPlaying(_init(false, "programPlaying", "A program is playing (dashboard)"))
    , d_panel(_init("robotPanel", "Control panel: connect a UrRobotPanel relay and open its value editor"))
    , m_shared(std::make_shared<UrRobotShared>())
    {
        m_shared->alive = true;
        m_shared->active = &p_active;
        m_shared->rtdeConnected = &d_connected;
        m_shared->joints = &d_joints;
        m_shared->tcpPose = &d_tcpPose;
        m_shared->wrench = &d_wrench;
        d_panel.setValue(UrRobotPanel(m_shared));
        p_programFile.add_callback(std::bind(&UrRobot::configChanged, this));
        p_active.add_callback(std::bind(&UrRobot::configChanged, this));
        p_robotIp.add_callback(std::bind(&UrRobot::configChanged, this));
        p_frequency.add_callback(std::bind(&UrRobot::configChanged, this));
        p_timeout.add_callback(std::bind(&UrRobot::configChanged, this));
        p_reconnectPeriod.add_callback(std::bind(&UrRobot::configChanged, this));
    }

    ~UrRobot() override {
        m_shared->alive = false;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_stop = true;
        }
        {
            std::lock_guard<std::mutex> lock(m_shared->mutex());
            m_dashboardStop = true;
        }
        m_wakeup.notify_all();
        m_shared->notify();
        if (m_thread.joinable()) m_thread.join();
        if (m_dashboardThread.joinable()) m_dashboardThread.join();
        m_shared->updateStatus([](UrRobotShared::Status & s) { s.blockActive = false; s.reachable = false; });
    }

protected:

    void on_validation(core::TaskEvent_TaskValidation *) override {
        configChanged();
        if (!m_thread.joinable()) m_thread = std::thread(&UrRobot::run, this);
        if (!m_dashboardThread.joinable()) m_dashboardThread = std::thread(&UrRobot::runDashboard, this);
    }

    void on_any_signal() override {
        update();
    }

private:
    // copy of the parameters, read by the background thread
    struct Config {
        bool active = false;
        std::string ip;
        double frequency = 500.0;
        double timeout = 0.1;
        double reconnect_period = 2.0;

        bool operator==(const Config & c) const {
            return active == c.active && ip == c.ip && frequency == c.frequency && timeout == c.timeout
                && reconnect_period == c.reconnect_period;
        }
    };

    // latest state received, written by the background thread
    struct State {
        unsigned long long seq = 0;
        urcl::vector6d_t q{}, pose{}, force{};
        int32_t robot_mode = -1;
        int32_t safety_mode = -1;
        uint32_t runtime_state = 0;
    };

    std::mutex m_mutex;
    std::condition_variable m_wakeup;
    std::thread m_thread;
    Config m_config;
    bool m_configChanged = false;
    bool m_stop = false;
    State m_state;
    std::atomic<bool> m_receiving{false};
    unsigned long long m_lastSeq = 0;

    std::shared_ptr<UrRobotShared> m_shared;
    std::thread m_dashboardThread;
    bool m_dashboardStop = false;     // read under the mutex of m_shared

    static std::vector<std::string> outputRecipe() {
        return {"timestamp", "actual_q", "actual_TCP_pose", "actual_TCP_force",
                "robot_mode", "safety_mode", "runtime_state"};
    }

    // main thread: parameters changed (or block validated). Only a real change reconnects, so that the parameters
    // can be connected to other blocks that refresh them
    void configChanged() {
        Config config;
        config.active = p_active.getValue();
        config.ip = p_robotIp.getValue();
        config.frequency = p_frequency.getValue();
        config.timeout = p_timeout.getValue();
        config.reconnect_period = p_reconnectPeriod.getValue();
        const std::string program = p_programFile.getValue();
        m_shared->updateStatus([&](UrRobotShared::Status & s) {
            if (s.robotIp != config.ip) s.reachable = false;
            s.blockActive = config.active;
            s.robotIp = config.ip;
            s.programFile = program;
        });
        m_shared->notify();
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            if (config == m_config) return;
            m_config = config;
            m_configChanged = true;
        }
        m_wakeup.notify_all();
    }

    // background thread: waits for the given duration, or until the configuration changes or the block is deleted
    bool waitOrInterrupted(double seconds) {
        std::unique_lock<std::mutex> lock(m_mutex);
        return m_wakeup.wait_for(lock, std::chrono::duration<double>(seconds),
                                 [this] { return m_stop || m_configChanged; });
    }

    // background thread: connection, reception and reconnection
    void run() {
        urcl::comm::INotifier notifier;
        std::unique_ptr<urcl::rtde_interface::RTDEClient> client;
        std::unique_ptr<urcl::rtde_interface::DataPackage> package;
        Config config;

        auto disconnect = [&]() {
            package.reset();
            client.reset();
            m_receiving = false;
        };

        while (true) {
            {
                std::lock_guard<std::mutex> lock(m_mutex);
                if (m_stop) break;
                if (m_configChanged) {
                    config = m_config;
                    m_configChanged = false;
                    if (client) {
                        std::cout << "[UrRobot] Configuration changed, disconnection" << std::endl;
                        disconnect();
                    }
                }
            }

            if (!config.active) {
                waitOrInterrupted(3600.0);
                continue;
            }

            if (!client) {
                try {
                    client = std::make_unique<urcl::rtde_interface::RTDEClient>(
                        config.ip, notifier, outputRecipe(), std::vector<std::string>(), config.frequency);
                    if (!client->init(1, std::chrono::milliseconds(1000), 1) || !client->start(true))
                        throw std::runtime_error("no answer from the robot");
                    package = std::make_unique<urcl::rtde_interface::DataPackage>(client->getOutputRecipe());
                    std::cout << "[UrRobot] Connected to " << config.ip << " at "
                              << client->getTargetFrequency() << " Hz" << std::endl;
                } catch (const std::exception & e) {
                    std::cerr << "[UrRobot] Cannot connect to " << config.ip << " (" << e.what()
                              << "), new attempt in " << config.reconnect_period << " s" << std::endl;
                    disconnect();
                    waitOrInterrupted(config.reconnect_period);
                    continue;
                }
            }

            // wait for the next package; nothing within the timeout = connection lost
            const auto timeout = std::chrono::milliseconds((long) (config.timeout * 1000.0));
            if (!client->getDataPackage(*package, timeout)) {
                std::cerr << "[UrRobot] No data from " << config.ip << " for " << config.timeout
                          << " s, connection lost" << std::endl;
                disconnect();
                waitOrInterrupted(config.reconnect_period);
                continue;
            }

            State state;
            package->getData("actual_q", state.q);
            package->getData("actual_TCP_pose", state.pose);
            package->getData("actual_TCP_force", state.force);
            package->getData("robot_mode", state.robot_mode);
            package->getData("safety_mode", state.safety_mode);
            package->getData("runtime_state", state.runtime_state);

            {
                std::lock_guard<std::mutex> lock(m_mutex);
                state.seq = m_state.seq + 1;
                m_state = state;
            }
            m_receiving = true;
        }

        disconnect();
    }

    // main thread: copies the latest state to the outputs
    void update() {
        const auto dashboard = m_shared->status();
        const bool remote = dashboard.reachable && dashboard.remoteControl;
        const bool powered = dashboard.reachable && dashboard.robotMode == "RUNNING";
        const bool playing = dashboard.reachable && dashboard.programState == "PLAYING";
        if (remote != d_remoteControl.getValue()) d_remoteControl.setValue(remote);
        if (powered != d_powered.getValue()) d_powered.setValue(powered);
        if (playing != d_programPlaying.getValue()) d_programPlaying.setValue(playing);

        const bool receiving = m_receiving;
        if (receiving != d_connected.getValue()) d_connected.setValue(receiving);
        if (!receiving) return;

        State state;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            state = m_state;
        }
        if (state.seq == m_lastSeq) return;
        m_lastSeq = state.seq;

        RobotJoints joints;
        joints.resize(6);
        for (unsigned i = 0; i < 6; i++) joints[i] = state.q[i];
        d_joints.setValue(joints);

        // UR pose: position in m, orientation as a rotation vector (axis * angle)
        d_tcpPose.setValue(Rigid(Vec3d(state.pose[0] * 1000.0, state.pose[1] * 1000.0, state.pose[2] * 1000.0),
                                 Quat::createFromRotationVector(state.pose[3], state.pose[4], state.pose[5])));

        d_wrench.setValue(Vec6d(state.force[0], state.force[1], state.force[2],
                                state.force[3], state.force[4], state.force[5]));

        if (state.robot_mode != d_robotMode.getValue()) {
            std::cout << "[UrRobot] robot mode " << d_robotMode.getValue() << " -> " << state.robot_mode << std::endl;
            d_robotMode.setValue(state.robot_mode);
        }

        if (state.safety_mode != d_safetyMode.getValue()) {
            std::cout << "[UrRobot] safety mode " << d_safetyMode.getValue() << " -> " << state.safety_mode << std::endl;
            d_safetyMode.setValue(state.safety_mode);
        }

        // runtime_state: 2 = playing
        const bool running = (state.runtime_state == 2);
        if (running != d_programRunning.getValue()) {
            std::cout << "[UrRobot] program running: " << (running ? "true" : "false") << std::endl;
            d_programRunning.setValue(running);
        }
    }

    // answer of the robot without the "Xxx: " prefix
    static std::string after(const std::string & answer, const std::string & prefix) {
        const auto p = answer.find(prefix);
        return p == std::string::npos ? answer : answer.substr(p + prefix.size());
    }

    // dashboard thread: reads the state every second and sends the commands of the panel
    void runDashboard() {
        static constexpr int POLL_PERIOD_MS = 1000;
        std::unique_ptr<urcl::DashboardClient> poll;   // persistent connection used to read the state
        std::string pollIp;
        bool pollRemote = false;

        while (true) {
            m_shared->wait(std::chrono::milliseconds(POLL_PERIOD_MS), m_dashboardStop);
            {
                std::lock_guard<std::mutex> lock(m_shared->mutex());
                if (m_dashboardStop) break;
            }

            const auto config = m_shared->status();
            if (!config.blockActive) {
                poll.reset();
                m_shared->updateStatus([](UrRobotShared::Status & s) { s.reachable = false; s.busy = false; });
                continue;
            }

            UrRobotShared::Command command;
            while (m_shared->popCommand(command)) executeDashboard(command, config);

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
    void executeDashboard(UrRobotShared::Command command, const UrRobotShared::Status & config) {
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
};

} // namespace assist::robot::ur
