#pragma once

#include <assist/core/model/nodes/SimpleTaskNode.h>
#include <assist/core/model/tasks/TaskInputs.h>
#include <assist/core/components/RTScheduler.h>
#include <assist/core/type/Vec.h>
#include <assist/core/type/RigidTypes.h>
#include <assist/robot/ToolBox.h>
#include <assist/robot/ur/UrMovePanel.h>

#include <ur_client_library/ur/ur_driver.h>
#include <ur_client_library/ur/instruction_executor.h>
#include <ur_client_library/rtde/data_package.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

// URScript installed with ur_client_library, found by CMake
#ifndef UR_CLIENT_LIBRARY_SCRIPT
#define UR_CLIENT_LIBRARY_SCRIPT "external_control.urscript"
#endif

namespace assist::robot::ur {

/*!
* \class UrMove
* \brief Motions of a Universal Robots arm from Assist (ur_client_library), without ROS
*
* - `active` = true: the block opens the connection used by the External Control program (ports 50001 to 50004
*   on this PC). The External Control program must then be started on the teach pendant. Do not run the ROS
*   driver at the same time: it uses the same ports.
* - `continuous` = false (point to point): each signal on `go` sends ONE motion, planned and executed by the robot:
*     - `linear` = false: moveJ to `targetJoints` (rad);
*     - `linear` = true : moveL to `targetPose` (mm, base frame), straight line of the tool.
*   While it runs, a keepalive is sent every 100 ms: if Assist stops, the robot program stops after 200 ms.
* - `continuous` = true: a signal on `go` starts the following of `targetJoints` (servoj, 500 Hz). It is refused
*   if the target is further than `start_tolerance` from the current position (do a point to point motion first).
*   The command sent to the robot moves at most at `stream_speed` and `stream_acceleration`, and slows down before
*   the target to stop on it, whatever the target does. If the robot receives
*   no command for 20 ms, the robot program stops. The following stops when `continuous` or `active` becomes false.
* - all parameters can be connected to other blocks (for instance `active` to a bool).
* - the outputs and the followed target are refreshed by the `tick` signal (a RTScheduler).
* - the `movePanel` output shows all the settings, the targets and the go / stop buttons (plugin assist_robot_ur_imgui).
*/
class UrMove : public core::SimpleTaskNode
             , public core::TaskInput_OnAnySignal
             , public core::TaskInput_OnSignal<core::RTEvent>
             , public core::TaskInput_OnTaskValidation {
public:
    // maximum speeds accepted whatever the parameters
    static constexpr double MAX_JOINT_SPEED = 1.0;      // rad/s
    static constexpr double MAX_TOOL_SPEED = 250.0;     // mm/s
    static constexpr double MAX_START_TOLERANCE = 0.2;  // rad
    static constexpr double MAX_STREAM_ACCELERATION = 4.0;  // rad/s2
    // continuous mode
    static constexpr double STREAM_PERIOD = 0.002;      // s (500 Hz, e-Series)
    static constexpr unsigned STREAM_TIMEOUT_MS = 20;   // the robot program stops without command for this duration

    Params<bool> p_active;
    Params<std::string> p_robotIp;
    Params<std::string> p_scriptFile;
    Params<bool> p_continuous;
    Params<bool> p_linear;
    Params<double> p_jointSpeed;
    Params<double> p_jointAcceleration;
    Params<double> p_toolSpeed;
    Params<double> p_toolAcceleration;
    Params<double> p_streamSpeed;
    Params<double> p_streamAcceleration;
    Params<double> p_startTolerance;

    DataLinkIn<RobotJoints> l_targetJoints;
    DataLinkIn<Rigid> l_targetPose;

    DataOut<bool> d_ready;
    DataOut<bool> d_moving;
    DataOut<bool> d_following;
    DataOut<bool> d_lastSucceeded;
    DataOut<UrMovePanel> d_panel;

    UrMove()
    : core::TaskInput_OnAnySignal("go", "Point to point: sends one motion. Continuous: starts the following of targetJoints")
    , core::TaskInput_OnSignal<core::RTEvent>("tick", "Refreshes the outputs and the followed target (connect a RTScheduler)")
    , p_active(_init(false, "active", "Take the control of the robot through the External Control program"))
    , p_robotIp(_init(std::string("10.0.10.101"), "robot_ip", "IP address of the robot controller"))
    , p_scriptFile(_init(std::string(UR_CLIENT_LIBRARY_SCRIPT),
                         "script_file", "URScript sent to the External Control program"))
    , p_continuous(_init(false, "continuous", "false: point to point motions, true: continuous following of targetJoints"))
    , p_linear(_init(false, "linear", "Point to point: false = moveJ to targetJoints, true = moveL (straight line) to targetPose"))
    , p_jointSpeed(_init(0.2, "joint_speed", "moveJ: speed of the leading joint (rad/s, max 1.0)"))
    , p_jointAcceleration(_init(0.5, "joint_acceleration", "moveJ: acceleration of the leading joint (rad/s2)"))
    , p_toolSpeed(_init(20.0, "tool_speed", "moveL: speed of the tool (mm/s, max 250)"))
    , p_toolAcceleration(_init(100.0, "tool_acceleration", "moveL: acceleration of the tool (mm/s2)"))
    , p_streamSpeed(_init(0.5, "stream_speed", "Continuous: maximum speed of each joint (rad/s, max 1.0)"))
    , p_streamAcceleration(_init(1.0, "stream_acceleration", "Continuous: maximum acceleration of each joint (rad/s2, max 4.0)"))
    , p_startTolerance(_init(0.05, "start_tolerance", "Continuous: maximum distance between the target and the robot to start (rad, max 0.2)"))
    , l_targetJoints(_init("targetJoints", "Target joints (rad), from the base to wrist 3 (moveJ and continuous)"))
    , l_targetPose(_init("targetPose", "moveL target (mm) in the base frame of the robot"))
    , d_ready(_init(false, "ready", "Connected and External Control program running: motions can be sent"))
    , d_moving(_init(false, "moving", "A point to point motion is being executed"))
    , d_following(_init(false, "following", "Continuous mode: the robot is following targetJoints"))
    , d_lastSucceeded(_init(false, "lastSucceeded", "True if the last point to point motion reached its target"))
    , d_panel(_init("movePanel", "Settings and command panel: connect a UrMovePanel relay and open its value editor"))
    , m_panel(std::make_shared<UrMoveShared>())
    {
        initPanel();
        p_active.add_callback(std::bind(&UrMove::configChanged, this));
        p_robotIp.add_callback(std::bind(&UrMove::configChanged, this));
        p_scriptFile.add_callback(std::bind(&UrMove::configChanged, this));
        p_continuous.add_callback(std::bind(&UrMove::streamSettingsChanged, this));
        p_streamSpeed.add_callback(std::bind(&UrMove::streamSettingsChanged, this));
        p_streamAcceleration.add_callback(std::bind(&UrMove::streamSettingsChanged, this));
    }

    ~UrMove() override {
        m_panel->alive = false;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_stop = true;
        }
        cancelRunningMotion();
        m_wakeup.notify_all();
        if (m_thread.joinable()) m_thread.join();
    }

protected:

    void on_validation(core::TaskEvent_TaskValidation *) override {
        configChanged();
        streamSettingsChanged();
        if (!m_thread.joinable()) m_thread = std::thread(&UrMove::run, this);
    }

    // "go"
    void on_any_signal() override { go(); }

    // "tick": refreshes the outputs and the followed target, in the main thread
    void on_signal(core::RTEvent *) override {
        if (m_following) updateStreamTarget();

        const bool ready = m_ready, moving = m_moving, following = m_following, succeeded = m_lastSucceeded;
        if (ready != d_ready.getValue()) d_ready.setValue(ready);
        if (moving != d_moving.getValue()) d_moving.setValue(moving);
        if (following != d_following.getValue()) d_following.setValue(following);
        if (succeeded != d_lastSucceeded.getValue()) d_lastSucceeded.setValue(succeeded);
    }

private:
    void go() {
        if (!m_ready) {
            std::cerr << "[UrMove] Refused: not ready (active? External Control program running?)" << std::endl;
            return;
        }
        if (m_moving || m_following) {
            std::cerr << "[UrMove] Refused: a motion is already running" << std::endl;
            return;
        }

        if (p_continuous.getValue()) startFollowing();
        else sendMotion();
    }

    // main thread: stop button of the panel
    void stopMotion() {
        m_followStop = true;
        cancelRunningMotion();
        m_wakeup.notify_all();
    }

    void initPanel() {
        UrMoveShared & s = *m_panel;
        s.alive = true;
        s.active = &p_active; s.robotIp = &p_robotIp; s.scriptFile = &p_scriptFile;
        s.continuous = &p_continuous; s.linear = &p_linear;
        s.jointSpeed = &p_jointSpeed; s.jointAcceleration = &p_jointAcceleration;
        s.toolSpeed = &p_toolSpeed; s.toolAcceleration = &p_toolAcceleration;
        s.streamSpeed = &p_streamSpeed; s.streamAcceleration = &p_streamAcceleration; s.startTolerance = &p_startTolerance;
        s.targetJoints = &l_targetJoints; s.targetPose = &l_targetPose;
        s.ready = &d_ready; s.moving = &d_moving; s.following = &d_following; s.lastSucceeded = &d_lastSucceeded;
        s.maxJointSpeed = MAX_JOINT_SPEED; s.maxToolSpeed = MAX_TOOL_SPEED;
        s.maxStreamAcceleration = MAX_STREAM_ACCELERATION; s.maxStartTolerance = MAX_START_TOLERANCE;
        s.go = [this]() { go(); };
        s.stop = [this]() { stopMotion(); };
        d_panel.setValue(UrMovePanel(m_panel));
    }

    struct Config {
        bool active = false;
        std::string ip;
        std::string script;

        bool operator==(const Config & c) const { return active == c.active && ip == c.ip && script == c.script; }
    };

    struct Command {
        bool linear = false;
        urcl::vector6d_t joints{};
        urcl::Pose pose;
        double speed = 0.0;
        double acceleration = 0.0;
    };

    std::mutex m_mutex;
    std::condition_variable m_wakeup;
    std::thread m_thread;
    Config m_config;
    bool m_configChanged = false;
    bool m_stop = false;
    Command m_command;
    bool m_hasCommand = false;
    bool m_streamRequested = false;
    urcl::vector6d_t m_streamTarget{};
    double m_startTolerance = 0.05;
    std::shared_ptr<urcl::InstructionExecutor> m_executor;   // shared with the main thread to cancel a motion
    std::shared_ptr<UrMoveShared> m_panel;
    std::atomic<bool> m_followStop{false};

    std::atomic<bool> m_programConnected{false};
    std::atomic<bool> m_ready{false};
    std::atomic<bool> m_moving{false};
    std::atomic<bool> m_following{false};
    std::atomic<bool> m_lastSucceeded{false};
    std::atomic<bool> m_continuous{false};
    std::atomic<double> m_streamSpeed{0.5};
    std::atomic<double> m_streamAcceleration{1.0};

    // main thread: connection parameters changed (only a real change reconnects, so that they can be connected
    // to other blocks that refresh them)
    void configChanged() {
        Config config;
        config.active = p_active.getValue();
        config.ip = p_robotIp.getValue();
        config.script = p_scriptFile.getValue();
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            if (config == m_config) return;
            m_config = config;
            m_configChanged = true;
        }
        if (!config.active) cancelRunningMotion();
        m_wakeup.notify_all();
    }

    // main thread: continuous mode settings, read at each cycle by the background thread
    void streamSettingsChanged() {
        m_continuous = p_continuous.getValue();
        m_streamSpeed = std::clamp(p_streamSpeed.getValue(), 0.0, MAX_JOINT_SPEED);
        m_streamAcceleration = std::clamp(p_streamAcceleration.getValue(), 0.0, MAX_STREAM_ACCELERATION);
        m_wakeup.notify_all();
    }

    void cancelRunningMotion() {
        std::shared_ptr<urcl::InstructionExecutor> executor;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            executor = m_executor;
        }
        if (executor && executor->isTrajectoryRunning()) {
            std::cout << "[UrMove] Cancelling the running motion" << std::endl;
            executor->cancelMotion();
        }
    }

    // main thread: reads targetJoints, false if not usable
    bool readTargetJoints(urcl::vector6d_t & q) {
        if (!l_targetJoints.isConnected() || l_targetJoints.getValue().size() != 6) return false;
        const RobotJoints & joints = l_targetJoints.getValue();
        for (unsigned i = 0; i < 6; i++) {
            if (!std::isfinite(joints[i])) return false;
            q[i] = joints[i];
        }
        return true;
    }

    // main thread: point to point motion
    void sendMotion() {
        Command cmd;
        cmd.linear = p_linear.getValue();

        if (cmd.linear) {
            if (!l_targetPose.isConnected()) {
                std::cerr << "[UrMove] Motion refused: targetPose is not connected" << std::endl;
                return;
            }
            const Rigid & pose = l_targetPose.getValue();
            const Vec3d rotvec = pose.getOrientation().quatToRotationVector();
            cmd.pose = urcl::Pose(pose.getCenter()[0] * 0.001, pose.getCenter()[1] * 0.001, pose.getCenter()[2] * 0.001,
                                  rotvec[0], rotvec[1], rotvec[2]);
            cmd.speed = std::clamp(p_toolSpeed.getValue(), 0.0, MAX_TOOL_SPEED) * 0.001;
            cmd.acceleration = std::max(p_toolAcceleration.getValue(), 0.0) * 0.001;
        } else {
            if (!readTargetJoints(cmd.joints)) {
                std::cerr << "[UrMove] Motion refused: targetJoints must be connected and contain 6 joints" << std::endl;
                return;
            }
            cmd.speed = std::clamp(p_jointSpeed.getValue(), 0.0, MAX_JOINT_SPEED);
            cmd.acceleration = std::max(p_jointAcceleration.getValue(), 0.0);
        }

        if (cmd.speed <= 0.0 || cmd.acceleration <= 0.0) {
            std::cerr << "[UrMove] Motion refused: speed and acceleration must be positive" << std::endl;
            return;
        }

        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_command = cmd;
            m_hasCommand = true;
        }
        m_moving = true;
        m_wakeup.notify_all();
    }

    // main thread: continuous mode
    void startFollowing() {
        urcl::vector6d_t target;
        if (!readTargetJoints(target)) {
            std::cerr << "[UrMove] Following refused: targetJoints must be connected and contain 6 joints" << std::endl;
            return;
        }
        if (m_streamSpeed <= 0.0 || m_streamAcceleration <= 0.0) {
            std::cerr << "[UrMove] Following refused: stream_speed and stream_acceleration must be positive" << std::endl;
            return;
        }
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_streamTarget = target;
            m_startTolerance = std::clamp(p_startTolerance.getValue(), 0.0, MAX_START_TOLERANCE);
            m_streamRequested = true;
        }
        m_following = true;
        m_wakeup.notify_all();
    }

    void updateStreamTarget() {
        urcl::vector6d_t target;
        if (!readTargetJoints(target)) return;   // the last valid target is kept
        std::lock_guard<std::mutex> lock(m_mutex);
        m_streamTarget = target;
    }

    // background thread: continuous following of m_streamTarget, until the mode, the configuration or the program
    // changes
    void follow(urcl::UrDriver & driver, double startTolerance) {
        urcl::rtde_interface::DataPackage package(driver.getRTDEOutputRecipe());
        urcl::vector6d_t q{};
        if (!driver.getDataPackage(package) || !package.getData("actual_q", q)) {
            std::cerr << "[UrMove] Following refused: current position of the robot unknown" << std::endl;
            return;
        }

        urcl::vector6d_t target;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            target = m_streamTarget;
        }
        double distance = 0.0;
        for (unsigned i = 0; i < 6; i++) distance = std::max(distance, std::abs(target[i] - q[i]));
        if (distance > startTolerance) {
            std::cerr << "[UrMove] Following refused: the target is " << distance << " rad from the robot (max "
                      << startTolerance << "). Do a point to point motion to the target first" << std::endl;
            return;
        }

        m_followStop = false;
        std::cout << "[UrMove] Following targetJoints" << std::endl;
        // the command starts from the current position at rest, then moves toward the target with a trapezoidal
        // speed profile: speed <= stream_speed, acceleration <= stream_acceleration, and braking before the target
        urcl::vector6d_t command = q;
        urcl::vector6d_t speed{};
        auto next = std::chrono::steady_clock::now();

        while (true) {
            {
                std::lock_guard<std::mutex> lock(m_mutex);
                if (m_stop || m_configChanged) break;
                target = m_streamTarget;
            }
            if (!m_continuous || m_followStop) break;
            if (!m_programConnected) {
                std::cerr << "[UrMove] External Control program stopped during the following" << std::endl;
                break;
            }

            const double maxSpeed = m_streamSpeed, maxAcceleration = m_streamAcceleration;
            const double dv = maxAcceleration * STREAM_PERIOD;
            for (unsigned i = 0; i < 6; i++) {
                const double error = target[i] - command[i];
                // fastest speed from which the joint can still stop on the target, braking by dv at each cycle
                const double brakingSpeed = dv * (std::sqrt(0.25 + 2.0 * std::abs(error) / (dv * STREAM_PERIOD)) - 0.5);
                const double wanted = std::copysign(std::min(maxSpeed, brakingSpeed), error);
                speed[i] += std::clamp(wanted - speed[i], -dv, dv);
                const double step = speed[i] * STREAM_PERIOD;
                if (std::abs(step) >= std::abs(error)) {
                    // target reached within this cycle
                    command[i] = target[i];
                    speed[i] = 0.0;
                } else {
                    command[i] += step;
                }
            }

            if (!driver.writeJointCommand(command, urcl::comm::ControlMode::MODE_SERVOJ,
                                          urcl::RobotReceiveTimeout::millisec(STREAM_TIMEOUT_MS))) {
                std::cerr << "[UrMove] Cannot send the command, following stopped" << std::endl;
                break;
            }

            next += std::chrono::microseconds((long) (STREAM_PERIOD * 1e6));
            const auto now = std::chrono::steady_clock::now();
            if (next < now) next = now;   // late: no catching up
            std::this_thread::sleep_until(next);
        }

        // back to idle: the robot stops and waits without timeout
        driver.writeJointCommand(command, urcl::comm::ControlMode::MODE_IDLE, urcl::RobotReceiveTimeout::off());
        std::cout << "[UrMove] Following stopped" << std::endl;
    }

    // background thread: connection and execution of the motions
    void run() {
        std::shared_ptr<urcl::UrDriver> driver;
        Config config;

        auto disconnect = [&]() {
            {
                std::lock_guard<std::mutex> lock(m_mutex);
                m_executor.reset();
                m_hasCommand = false;
                m_streamRequested = false;
            }
            if (driver) {
                driver->stopControl();
                driver.reset();
                std::cout << "[UrMove] Control of the robot released" << std::endl;
            }
            m_programConnected = false;
            m_ready = false;
            m_moving = false;
            m_following = false;
        };

        while (true) {
            Command cmd;
            bool hasCommand = false;
            bool streamRequested = false;
            double startTolerance = 0.0;
            {
                std::unique_lock<std::mutex> lock(m_mutex);
                if (m_stop) break;
                if (m_configChanged) {
                    config = m_config;
                    m_configChanged = false;
                    lock.unlock();
                    disconnect();
                    lock.lock();
                }
                if (m_hasCommand) {
                    cmd = m_command;
                    m_hasCommand = false;
                    hasCommand = true;
                }
                if (m_streamRequested) {
                    m_streamRequested = false;
                    streamRequested = true;
                    startTolerance = m_startTolerance;
                }
            }

            if (!config.active) {
                std::unique_lock<std::mutex> lock(m_mutex);
                m_wakeup.wait_for(lock, std::chrono::seconds(3600), [this] { return m_stop || m_configChanged; });
                continue;
            }

            if (!driver) {
                try {
                    urcl::UrDriverConfiguration driver_config;
                    driver_config.robot_ip = config.ip;
                    driver_config.script_file = config.script;
                    driver_config.output_recipe = {"timestamp", "actual_q", "speed_scaling",
                                                   "robot_mode", "safety_mode", "runtime_state"};
                    driver_config.input_recipe = {"speed_slider_mask", "speed_slider_fraction"};
                    driver_config.headless_mode = false;
                    driver_config.socket_reconnect_attempts = 1;
                    driver_config.socket_reconnection_timeout = std::chrono::milliseconds(1000);
                    driver_config.rtde_initialization_attempts = 1;
                    driver_config.handle_program_state = [this](bool connected) {
                        m_programConnected = connected;
                        std::cout << "[UrMove] External Control program "
                                  << (connected ? "connected" : "disconnected") << std::endl;
                    };
                    driver = std::make_shared<urcl::UrDriver>(driver_config);
                    driver->startRTDECommunication(true);
                    {
                        std::lock_guard<std::mutex> lock(m_mutex);
                        m_executor = std::make_shared<urcl::InstructionExecutor>(driver);
                    }
                    std::cout << "[UrMove] Connected to " << config.ip
                              << ": start the External Control program on the teach pendant" << std::endl;
                } catch (const std::exception & e) {
                    std::cerr << "[UrMove] Cannot connect to " << config.ip << " (" << e.what()
                              << "). Is the ROS driver still running? New attempt in 2 s" << std::endl;
                    disconnect();
                    std::unique_lock<std::mutex> lock(m_mutex);
                    m_wakeup.wait_for(lock, std::chrono::seconds(2), [this] { return m_stop || m_configChanged; });
                    continue;
                }
            }

            m_ready = m_programConnected.load();

            if (hasCommand && m_ready) {
                std::shared_ptr<urcl::InstructionExecutor> executor;
                {
                    std::lock_guard<std::mutex> lock(m_mutex);
                    executor = m_executor;
                }
                bool succeeded = false;
                try {
                    if (cmd.linear) {
                        std::cout << "[UrMove] moveL" << std::endl;
                        succeeded = executor->moveL(cmd.pose, cmd.acceleration, cmd.speed);
                    } else {
                        std::cout << "[UrMove] moveJ" << std::endl;
                        succeeded = executor->moveJ(cmd.joints, cmd.acceleration, cmd.speed);
                    }
                } catch (const std::exception & e) {
                    std::cerr << "[UrMove] Motion failed: " << e.what() << std::endl;
                }
                std::cout << "[UrMove] Motion " << (succeeded ? "done" : "NOT completed") << std::endl;
                m_lastSucceeded = succeeded;
                m_moving = false;
                continue;
            }

            if (streamRequested && m_ready) {
                try {
                    follow(*driver, startTolerance);
                } catch (const std::exception & e) {
                    std::cerr << "[UrMove] Following failed: " << e.what() << std::endl;
                }
                m_following = false;
                continue;
            }

            if (hasCommand || streamRequested) {
                std::cerr << "[UrMove] Dropped: the External Control program is not running" << std::endl;
                m_moving = false;
                m_following = false;
            }

            std::unique_lock<std::mutex> lock(m_mutex);
            m_wakeup.wait_for(lock, std::chrono::milliseconds(100),
                              [this] { return m_stop || m_configChanged || m_hasCommand || m_streamRequested; });
        }

        disconnect();
    }
};

} // namespace assist::robot::ur
