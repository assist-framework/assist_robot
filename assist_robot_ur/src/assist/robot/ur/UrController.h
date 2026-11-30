#pragma once

#include <assist/core/type/RigidTypes.h>
#include <assist/core/type/Vec.h>
#include <assist/robot/RobotModel.h>
#include <assist/robot/ur/UrKinematics.h>
#include <assist/robot/ur/UrFollowRecorder.h>
#include <assist/robot/ur/UrRobotShared.h>

#include <ur_client_library/ur/ur_driver.h>
#include <ur_client_library/ur/instruction_executor.h>
#include <ur_client_library/rtde/data_package.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <iostream>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

namespace assist::robot::ur {

/*!
* \brief Control of a Universal Robots arm with ur_client_library, independent of the node UrRobot
*
* Connection, robot thread (one cycle per RTDE package, 2 ms), continuous following and point to point motions (own
* thread, they are blocking). The measures are given to `publish`, called in the robot thread.
*/
class UrController {
public:
    static constexpr unsigned STREAM_TIMEOUT_MS = 36;   // the robot program stops without command for this duration: 20 ms + one frame at 60 Hz

    struct Config {
        bool active = false;
        std::string ip;
        std::string script;
        bool operator==(const Config & c) const { return active == c.active && ip == c.ip && script == c.script; }
    };

    struct Motion {
        bool linear = false;
        Pose target;
        double speed = 0.0, acceleration = 0.0;
    };

    struct StreamSettings {
        bool continuous = false;
        double speed = 30.0, acceleration = 200.0, rotSpeed = 20.0;
        bool relative = true, positionOnly = true;
        double jointLimitRatio = 0.5;
        bool robotIk = false;   // following: the robot computes the IK (MODE_POSE), test against the IK of Assist
        bool record = false;    // following: writes a CSV file at the end
    };

    using Publish = std::function<void(const Joints & q, const Pose & tcp, const Joints & wrench)>;

    UrController(const RobotModel & model, std::shared_ptr<UrRobotShared> shared, Publish publish)
    : m_shared(std::move(shared)), m_publish(std::move(publish)), m_ik{model} {}
    ~UrController() { requestStop(); join(); }

    void start() { if (!m_thread.joinable()) m_thread = std::thread(&UrController::run, this); }
    void requestStop() {
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_stop = true;
        }
        cancelRunningMotion();
        m_wakeup.notify_all();
    }
    void join() { if (m_thread.joinable()) m_thread.join(); }

    void setConfig(const Config & config) {
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            if (config == m_config) return;
            m_config = config;
            m_configChanged = true;
        }
        if (!config.active) cancelRunningMotion();
        m_wakeup.notify_all();
    }
    void setStreamSettings(const StreamSettings & s) {
        m_continuous = s.continuous;
        m_streamSpeed = s.speed;
        m_streamAcceleration = s.acceleration;
        m_streamRotSpeed = s.rotSpeed;
        m_relative = s.relative;
        m_positionOnly = s.positionOnly;
        m_jointLimitRatio = s.jointLimitRatio;
        m_robotIk = s.robotIk;
        m_record = s.record;
    }
    bool streamValid() const {
        return m_streamSpeed > 0.0 && m_streamAcceleration > 0.0 && m_streamRotSpeed > 0.0;
    }
    void setTarget(const Pose & target) {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_target = target;
        m_hasTarget = true;
    }

    void requestMotion(const Motion & motion) {
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_motion = motion;
            m_hasMotion = true;
            m_moving = true;
        }
        m_wakeup.notify_all();
    }
    void requestFollowing(const Pose & target, double startTolerance, double startRotTolerance, bool zeroForceOnFollow) {
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_target = target;
            m_hasTarget = true;
            m_startTolerance = startTolerance;
            m_startRotTolerance = startRotTolerance;
            m_zeroForceOnFollow = zeroForceOnFollow;
            m_followRequested = true;
            m_following = true;
        }
        m_wakeup.notify_all();
    }
    // stops the following only (a point to point motion keeps running)
    void pauseFollowing() {
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_followRequested = false;
        }
        m_followStop = true;
        m_wakeup.notify_all();
    }
    // Stop of the Motion tab: cancels the motion or stops the following (the robot program keeps running)
    void stopMotion() {
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_followRequested = false;   // a request not yet started is cancelled too
        }
        m_followStop = true;
        cancelRunningMotion();
        m_wakeup.notify_all();
    }
    void requestZeroForce() { m_zeroForce = true; }

    bool ready() const { return m_ready; }
    bool receiving() const { return m_receiving; }
    bool moving() const { return m_moving; }
    bool following() const { return m_following; }
    bool lastSucceeded() const { return m_lastSucceeded; }
    bool continuous() const { return m_continuous; }
    std::string warning() const {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_followWarning;
    }

private:
    static urcl::Pose toUrPose(const Pose & p) {
        const Vec3d r = p.orientation.quatToRotationVector();
        return urcl::Pose(p.position[0] * 0.001, p.position[1] * 0.001, p.position[2] * 0.001, r[0], r[1], r[2]);
    }

    // requests of the main thread, read once per cycle
    struct Requests {
        bool followRequested = false;
        double startTolerance = 0.0, startRotTolerance = 0.0;
        Pose target;
        bool hasTarget = false;
        bool zeroForceOnFollow = false;
    };

    // measures of one package from the robot
    struct Measures {
        Joints q{}, tcp{}, force{};
        int32_t robotMode = -1, safetyMode = -1;
        uint32_t runtimeState = 0;
        Pose current;
    };

    // robot thread: connection, then one cycle per RTDE package (2 ms)
    void run() {
        while (true) {
            Requests r;
            if (!readRequests(r)) break;

            if (!m_threadConfig.active) {
                waitFor(std::chrono::milliseconds(100));
                continue;
            }
            if (!m_driver && !connectRobot()) continue;

            Measures m;
            if (!readPackage(m)) continue;
            if (!m_limitsRead) readLimits();
            publishMeasures(m);

            if (r.followRequested && !m_isFollowing) tryStartFollowing(r, m);
            if (m_isFollowing) followCycle(r, m);
            if (m_zeroForce.exchange(false)) zeroForceSensor();

            // Assist data
            m_publish(m.q, m.current, m.force);
        }
        disconnectRobot();
    }
    void stopFollowing() {
        if (m_isFollowing && m_driver)
            m_driver->writeJointCommand(urcl::vector6d_t{}, urcl::comm::ControlMode::MODE_IDLE, urcl::RobotReceiveTimeout::off());
        if (m_isFollowing) std::cout << "[UrRobot] Following stopped" << std::endl;
        m_recorder.stop();
        m_isFollowing = false;
        m_following = false;
    }
    void disconnectRobot() {
        stopFollowing();
        cancelRunningMotion();
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_executor.reset();
            m_hasMotion = false;
            m_followRequested = false;
        }
        m_wakeup.notify_all();
        if (m_motionThread.joinable()) m_motionThread.join();
        if (m_driver) {
            m_driver->stopControl();
            m_driver.reset();
            std::cout << "[UrRobot] Control of the robot released" << std::endl;
        }
        m_package.reset();
        m_programConnected = false;
        m_receiving = false;
        m_ready = false;
        m_moving = false;
        m_shared->updateStatus([](UrRobotShared::Status & s) { s.rtdeConnected = false; });
    }
    void waitFor(std::chrono::milliseconds duration) {
        std::unique_lock<std::mutex> lock(m_mutex);
        m_wakeup.wait_for(lock, duration, [this] { return m_stop || m_configChanged; });
    }
    // false: the thread has to stop
    bool readRequests(Requests & r) {
        std::unique_lock<std::mutex> lock(m_mutex);
        if (m_stop) return false;
        if (m_configChanged) {
            m_threadConfig = m_config;
            lock.unlock();
            disconnectRobot();
            lock.lock();
            m_configChanged = false;
        }
        r.followRequested = m_followRequested;
        m_followRequested = false;
        r.startTolerance = m_startTolerance;
        r.startRotTolerance = m_startRotTolerance;
        r.target = m_target;
        r.hasTarget = m_hasTarget;
        r.zeroForceOnFollow = m_zeroForceOnFollow;
        return true;
    }
    // false: not connected, the attempt has to be done again
    bool connectRobot() {
        try {
            urcl::UrDriverConfiguration driver_config;
            driver_config.robot_ip = m_threadConfig.ip;
            driver_config.script_file = m_threadConfig.script;
            driver_config.output_recipe = {"timestamp", "actual_q", "actual_TCP_pose", "actual_TCP_force",
                                           "speed_scaling", "robot_mode", "safety_mode", "runtime_state"};
            driver_config.input_recipe = {"speed_slider_mask", "speed_slider_fraction"};
            driver_config.headless_mode = false;
            driver_config.socket_reconnect_attempts = 1;
            driver_config.socket_reconnection_timeout = std::chrono::milliseconds(1000);
            driver_config.rtde_initialization_attempts = 1;
            driver_config.handle_program_state = [this](bool connected) {
                m_programConnected = connected;
                m_ready = connected;
                std::cout << "[UrRobot] External Control program " << (connected ? "connected" : "disconnected") << std::endl;
            };
            m_driver = std::make_shared<urcl::UrDriver>(driver_config);
            // no background read: this thread reads each package, at the pace of the robot
            m_driver->startRTDECommunication(false);
            try { m_driver->startPrimaryClientCommunication(); } catch (const std::exception &) {}
            m_limitsRead = false;
            m_package = std::make_unique<urcl::rtde_interface::DataPackage>(m_driver->getRTDEOutputRecipe());
            auto executor = std::make_shared<urcl::InstructionExecutor>(m_driver);
            {
                std::lock_guard<std::mutex> lock(m_mutex);
                m_executor = executor;
            }
            m_motionThread = std::thread(&UrController::runMotions, this, executor);
            std::cout << "[UrRobot] Connected to " << m_threadConfig.ip
                      << ": start the External Control program (Play on the Robot tab, or teach pendant)" << std::endl;
        } catch (const std::exception & e) {
            std::cerr << "[UrRobot] Cannot connect to " << m_threadConfig.ip << " (" << e.what()
                      << "). Is the ROS driver still running? New attempt in 2 s" << std::endl;
            disconnectRobot();
            waitFor(std::chrono::seconds(2));
            return false;
        }
        return true;
    }
    // one package from the robot (blocks until the next one, 2 ms); false: connection lost
    bool readPackage(Measures & m) {
        auto & q = m.q;
        auto & tcp = m.tcp;
        auto & force = m.force;
        if (!m_driver->getDataPackageBlocking(m_package)) {
            std::cerr << "[UrRobot] No data from the robot, connection lost: new attempt in 2 s" << std::endl;
            disconnectRobot();
            waitFor(std::chrono::seconds(2));
            return false;
        }
        m_package->getData("actual_q", q);
        m_package->getData("actual_TCP_pose", tcp);
        m_package->getData("actual_TCP_force", force);
        m_package->getData("robot_mode", m.robotMode);
        m_package->getData("safety_mode", m.safetyMode);
        m_package->getData("runtime_state", m.runtimeState);
        m_receiving = true;
        return true;
    }
    void readLimits() {
        if (auto config = m_driver->getPrimaryClient()->getConfigurationData()) {
            for (unsigned i = 0; i < 6; i++) {
                m_limits.speed[i] = config->joint_motion_limits_[i].joint_max_speed;
                m_limits.acceleration[i] = config->joint_motion_limits_[i].joint_max_acceleration;
                m_limits.minPosition[i] = config->joint_position_limits_[i].joint_min_limit;
                m_limits.maxPosition[i] = config->joint_position_limits_[i].joint_max_limit;
            }
            m_limitsRead = true;
            std::cout << "[UrRobot] Joint limits of the robot (rad/s):";
            for (unsigned i = 0; i < 6; i++) std::cout << " " << m_limits.speed[i];
            std::cout << ", positions (rad):";
            for (unsigned i = 0; i < 6; i++) std::cout << " [" << m_limits.minPosition[i] << " " << m_limits.maxPosition[i] << "]";
            std::cout << std::endl;
        }
    }
    void publishMeasures(Measures & m) {
        const auto & tcp = m.tcp;
        const auto & q = m.q;
        const auto & force = m.force;
        const Pose & current = m.current;
        m.current.position = Vec3d(tcp[0] * 1000.0, tcp[1] * 1000.0, tcp[2] * 1000.0);
        m.current.orientation = Quat::createFromRotationVector(tcp[3], tcp[4], tcp[5]);

        m_shared->updateStatus([&](UrRobotShared::Status & s) {
            s.rtdeConnected = true;
            for (unsigned i = 0; i < 6; i++) { s.q[i] = q[i]; s.wrench[i] = force[i]; }
            s.tcp = Rigid(current.position, current.orientation);
        });
    }
    void tryStartFollowing(const Requests & r, const Measures & m) {
        const Pose & target = r.target;
        const bool hasTarget = r.hasTarget;
        const double startTolerance = r.startTolerance, startRotTolerance = r.startRotTolerance;
        const auto & q = m.q;
        const Pose & current = m.current;
        const bool relative = m_relative, positionOnly = m_positionOnly;
        const double distance = relative ? 0.0 : (target.position - current.position).norm();
        Quat diff = target.orientation * current.orientation.inverse();
        const double angle = (relative || positionOnly) ? 0.0 : diff.quatToRotationVector().norm() * 180.0 / M_PI;
        if (!m_ready || m_moving) {
            std::cerr << "[UrRobot] Following refused: not ready or a motion is running" << std::endl;
            m_following = false;
        } else if (!hasTarget || distance > startTolerance || angle > startRotTolerance) {
            std::cerr << "[UrRobot] Following refused: the target is " << distance << " mm and " << angle
                      << " deg from the tool (max " << startTolerance << " mm, " << startRotTolerance
                      << " deg). Do a point to point motion to the target first" << std::endl;
            m_following = false;
        } else if (const Pose model = m_ik.forward(Joints{q[0], q[1], q[2], q[3], q[4], q[5]});
                   (model.position - current.position).norm() > 1.0) {
            std::cerr << "[UrRobot] Following refused: the tool measured by the robot is "
                      << (model.position - current.position).norm() << " mm from the flange of the model."
                      << " Is a TCP offset set on the teach pendant? It is not supported" << std::endl;
            m_following = false;
        } else {
            for (unsigned i = 0; i < 6; i++) { m_ikJoints[i] = q[i]; m_jointFollower.command[i] = q[i]; m_jointFollower.speed[i] = 0.0; }
            m_unreachable = false;
            {
                std::lock_guard<std::mutex> lock(m_mutex);
                m_followWarning.clear();
            }
            m_follower.command = current;
            m_follower.speed = Vec3d(0, 0, 0);
            m_follower.rotSpeed = 0.0;
            // re-alignment: the target at the start corresponds to the current tool
            m_offset.relative = relative;
            m_offset.positionOnly = positionOnly;
            m_offset.position = current.position - target.position;
            m_offset.orientation = target.orientation.inverse() * current.orientation;
            m_offset.start = current.orientation;
            m_followStop = false;
            m_isFollowing = true;
            m_followRobotIk = m_robotIk;
            if (m_record) m_recorder.start(m_followRobotIk);
            if (m_followRobotIk) std::cout << "[UrRobot] Following with the IK of the robot (MODE_POSE)" << std::endl;
            if (r.zeroForceOnFollow) m_zeroForce = true;
            std::cout << "[UrRobot] Following target (" << (relative ? "relative" : "absolute") << ", "
                      << (positionOnly ? "position only" : "position and orientation") << ")" << std::endl;
        }
    }
    void followCycle(const Requests & r, const Measures & m) {
        const Pose & target = r.target;
        m_recorder.add({m_follower.command, m.current, m.q, m.robotMode, m.safetyMode, m.runtimeState});
        if (m_followStop || !m_continuous || !m_programConnected) {
            if (!m_programConnected) std::cerr << "[UrRobot] External Control program stopped during the following" << std::endl;
            stopFollowing();
        } else {
            m_follower.step(m_offset.apply(target), m_streamSpeed, m_streamAcceleration, m_streamRotSpeed);

            if (!(m_followRobotIk ? sendRobotIk() : sendAssistIk())) {
                std::cerr << "[UrRobot] Cannot send the command, following stopped" << std::endl;
                stopFollowing();
            }
        }
    }
    // following: IK computed in Assist, joints sent to the robot
    bool sendAssistIk() {
        const auto [reached, atLimit] = ikStep(m_ik, m_follower.command, m_limits, m_ikJoints);

        if (!reached) {
            // the tool command comes back to what the robot can do (no wind-up out of reach)
            m_follower.command = m_ik.forward(m_ikJoints);
        }
        if (reached != !m_unreachable) {
            m_unreachable = !reached;
            static const char * names[6] = {"base", "shoulder", "elbow", "wrist 1", "wrist 2", "wrist 3"};
            std::string warning;
            if (m_unreachable) {
                warning = atLimit >= 0 ? std::string("Joint limit (") + names[atLimit] + "): the robot follows as close as possible"
                                       : std::string("Target out of reach: the robot follows as close as possible");
                std::cerr << "[UrRobot] " << warning << std::endl;
            }
            std::lock_guard<std::mutex> lock(m_mutex);
            m_followWarning = warning;
        }

        m_jointFollower.step(m_ikJoints, m_limits, m_jointLimitRatio);
        urcl::vector6d_t command;
        for (unsigned i = 0; i < 6; i++) command[i] = m_jointFollower.command[i];
        return m_driver->writeJointCommand(command, urcl::comm::ControlMode::MODE_SERVOJ,
                                           urcl::RobotReceiveTimeout::millisec(STREAM_TIMEOUT_MS));
    }

    // following: pose sent to the robot, which computes the IK (get_inverse_kin of external_control.urscript)
    bool sendRobotIk() {
        const urcl::Pose p = toUrPose(m_follower.command);
        return m_driver->writeJointCommand(urcl::vector6d_t{p.x, p.y, p.z, p.rx, p.ry, p.rz}, urcl::comm::ControlMode::MODE_POSE,
                                           urcl::RobotReceiveTimeout::millisec(STREAM_TIMEOUT_MS));
    }

    // zero of the force sensor (needs the External Control program)
    void zeroForceSensor() {
        if (!m_programConnected) std::cerr << "[UrRobot] Zero of the force sensor refused: External Control program not running" << std::endl;
        else if (m_driver->zeroFTSensor()) std::cout << "[UrRobot] Force sensor zeroed" << std::endl;
        else std::cerr << "[UrRobot] Zero of the force sensor failed" << std::endl;
    }
    // motion thread: executes the blocking point to point motions
    void runMotions(std::shared_ptr<urcl::InstructionExecutor> executor) {
        while (true) {
            Motion motion;
            {
                std::unique_lock<std::mutex> lock(m_mutex);
                m_wakeup.wait(lock, [this] { return m_stop || m_configChanged || m_hasMotion || !m_executor; });
                if (m_stop || m_configChanged || !m_executor) return;
                motion = m_motion;
                m_hasMotion = false;
            }
            bool succeeded = false;
            try {
                if (motion.linear) {
                    std::cout << "[UrRobot] moveL" << std::endl;
                    succeeded = executor->moveL(toUrPose(motion.target), motion.acceleration, motion.speed);
                } else {
                    std::cout << "[UrRobot] moveJ" << std::endl;
                    succeeded = executor->moveJ(urcl::MotionTarget(toUrPose(motion.target)), motion.acceleration, motion.speed);
                }
            } catch (const std::exception & e) {
                std::cerr << "[UrRobot] Motion failed: " << e.what() << std::endl;
            }
            std::cout << "[UrRobot] Motion " << (succeeded ? "done" : "NOT completed") << std::endl;
            m_lastSucceeded = succeeded;
            m_moving = false;
        }
    }
    void cancelRunningMotion() {
        std::shared_ptr<urcl::InstructionExecutor> executor;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            executor = m_executor;
        }
        if (executor && executor->isTrajectoryRunning()) {
            std::cout << "[UrRobot] Cancelling the running motion" << std::endl;
            executor->cancelMotion();
        }
    }

    std::shared_ptr<UrRobotShared> m_shared;
    Publish m_publish;

    // ---------------- state shared with the threads (m_mutex)
    mutable std::mutex m_mutex;
    std::condition_variable m_wakeup;
    std::thread m_thread;
    bool m_stop = false;
    Config m_config;
    bool m_configChanged = false;
    Pose m_target;
    bool m_hasTarget = false;
    Motion m_motion;
    bool m_hasMotion = false;
    bool m_followRequested = false;
    bool m_zeroForceOnFollow = false;
    double m_startTolerance = 5.0, m_startRotTolerance = 5.0;
    std::shared_ptr<urcl::InstructionExecutor> m_executor;
    std::thread m_motionThread;
    std::string m_followWarning;

    std::atomic<bool> m_programConnected{false};
    std::atomic<bool> m_zeroForce{false};      // zero of the force sensor requested (Motion tab or start of the following)
    std::atomic<bool> m_receiving{false};
    std::atomic<bool> m_ready{false};
    std::atomic<bool> m_moving{false};
    std::atomic<bool> m_following{false};
    std::atomic<bool> m_lastSucceeded{false};
    std::atomic<bool> m_followStop{false};
    std::atomic<bool> m_continuous{false};
    std::atomic<double> m_streamSpeed{30.0}, m_streamAcceleration{200.0}, m_streamRotSpeed{20.0};
    std::atomic<bool> m_relative{true}, m_positionOnly{true};
    std::atomic<double> m_jointLimitRatio{0.5};
    std::atomic<bool> m_robotIk{false}, m_record{false};

    // ---------------- state of the robot thread (used only by this thread)
    Ik m_ik;
    std::shared_ptr<urcl::UrDriver> m_driver;
    std::unique_ptr<urcl::rtde_interface::DataPackage> m_package;
    Config m_threadConfig;
    Follower m_follower;
    JointFollower m_jointFollower;
    Joints m_ikJoints{};
    JointLimits m_limits;
    bool m_limitsRead = false;
    bool m_unreachable = false;
    Offset m_offset;
    bool m_isFollowing = false;
    bool m_followRobotIk = false;     // value of m_robotIk at the start of the following
    UrFollowRecorder m_recorder;
};

} // namespace assist::robot::ur
