#pragma once

#include <assist/haptics/AsyncControl.h>
#include <assist/core/model/tasks/TaskInputs.h>
#include <assist/core/type/Vec.h>
#include <assist/core/type/RigidTypes.h>
#include <assist/robot/ur/UrRobotShared.h>
#include <assist/robot/ur/UrMotionShared.h>
#include <assist/robot/ur/UrKinematics.h>
#include <assist/robot/ur/UrDashboard.h>
#include <assist/robot/models/UR3E_ICube_Robot.h>
#include <assist/robot/Robot.h>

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

// URScript installed with ur_client_library, found by CMake
#ifndef UR_CLIENT_LIBRARY_SCRIPT
#define UR_CLIENT_LIBRARY_SCRIPT "external_control.urscript"
#endif

namespace assist::robot::ur {

/*!
* \class UrRobot
* \brief Universal Robots arm driven from Assist (ur_client_library), driven by `target` and `sync`.
* Documentation of the block: UrRobot.cpp.
*/
class UrRobot : public core::TaskInput_OnSignal<haptics::HapticControl>
              , public core::TaskInput_OnModification
              , public core::TaskInput_OnTaskValidation
              , public Robot {
public:
    // limits applied whatever the parameters
    static constexpr double MAX_JOINT_SPEED = 1.0;          // rad/s (moveJ)
    static constexpr double MAX_TOOL_SPEED = 250.0;         // mm/s (moveL and following)
    static constexpr double MAX_TOOL_ACCELERATION = 1000.0; // mm/s2
    static constexpr double MAX_ROT_SPEED = 90.0;           // deg/s (following)
    static constexpr double MAX_START_TOLERANCE = 20.0;     // mm
    static constexpr double MAX_START_ROT_TOLERANCE = 10.0; // deg
    static constexpr unsigned STREAM_TIMEOUT_MS = 36;       // the robot program stops without command for this duration: 20 ms + one frame at 60 Hz
    static constexpr double MAX_JOINT_LIMIT_RATIO = 0.9;    // fraction of the joint limits of the robot

    // ---------------- pins (besides sync, and end_effector from Robot)
    DataLinkIn<Rigid> l_target;

    // ---------------- configuration (hidden parameters, set on the tabs)
    Params<bool> p_active;
    Params<std::string> p_robotIp;
    Params<std::string> p_scriptFile;
    Params<std::string> p_programFile;
    Params<bool> p_continuous;
    Params<bool> p_linear;
    Params<double> p_jointSpeed;
    Params<double> p_jointAcceleration;
    Params<double> p_toolSpeed;
    Params<double> p_toolAcceleration;
    Params<double> p_streamSpeed;
    Params<double> p_streamAcceleration;
    Params<double> p_streamRotSpeed;
    Params<double> p_startTolerance;
    Params<double> p_startRotTolerance;
    Params<bool> p_relative;
    Params<bool> p_positionOnly;
    Params<double> p_jointLimitRatio;

    // ---------------- state (hidden parameters, refreshed in the main thread)
    Params<bool> p_connected;
    Params<bool> p_ready;
    Params<bool> p_moving;
    Params<bool> p_following;
    Params<bool> p_lastSucceeded;

    // ---------------- measures of the force sensor (hidden parameters, linkable; robot thread)
    Params<Vec3d> p_measuredForce;
    Params<Vec3d> p_measuredTorque;
    Params<bool> p_zeroForceOnFollow;

    UrRobot()
    : core::TaskInput_OnSignal<haptics::HapticControl>("sync", "Resume: start the continuous following, pause: stop it")
    , l_target(_init("target", "Pose of the tool to reach, in the frame of end_effector"))
    , p_active(_init(false, "active", "Take the control of the robot (ports for the External Control program)"))
    , p_robotIp(_init(std::string("10.0.10.101"), "robot_ip", "IP address of the robot controller"))
    , p_scriptFile(_init(std::string(UR_CLIENT_LIBRARY_SCRIPT), "script_file", "URScript sent to the External Control program"))
    , p_programFile(_init(std::string("external_control.urp"), "program_file", "Program loaded by Play (saved on the robot)"))
    , p_continuous(_init(false, "continuous", "false: point to point motions, true: continuous following of target"))
    , p_linear(_init(false, "linear", "Point to point: false = moveJ (robot IK), true = moveL (straight line)"))
    , p_jointSpeed(_init(0.2, "joint_speed", "moveJ: speed of the leading joint (rad/s, max 1.0)"))
    , p_jointAcceleration(_init(0.5, "joint_acceleration", "moveJ: acceleration of the leading joint (rad/s2)"))
    , p_toolSpeed(_init(20.0, "tool_speed", "moveL: speed of the tool (mm/s, max 250)"))
    , p_toolAcceleration(_init(100.0, "tool_acceleration", "moveL: acceleration of the tool (mm/s2)"))
    , p_streamSpeed(_init(30.0, "stream_speed", "Following: maximum speed of the tool on each axis (mm/s, max 250)"))
    , p_streamAcceleration(_init(200.0, "stream_acceleration", "Following: maximum acceleration of the tool on each axis (mm/s2, max 1000)"))
    , p_streamRotSpeed(_init(20.0, "stream_rot_speed", "Following: maximum rotation speed of the tool (deg/s, max 90)"))
    , p_startTolerance(_init(5.0, "start_tolerance", "Following refused if the target is further from the tool (mm, max 20)"))
    , p_startRotTolerance(_init(5.0, "start_rot_tolerance", "Following refused if the target orientation differs more (deg, max 10)"))
    , p_relative(_init(true, "relative", "Following: re-align the target on the tool at the start, then follow its displacements"))
    , p_positionOnly(_init(true, "position_only", "Following: follow the position only, the orientation of the tool is kept"))
    , p_jointLimitRatio(_init(0.5, "joint_limit_ratio", "Following: fraction of the speed and acceleration limits of the joints of the robot (max 0.9)"))
    , p_connected(_init(false, "connected", "State: RTDE data received from the robot"))
    , p_ready(_init(false, "ready", "State: External Control program running, motions can be sent"))
    , p_moving(_init(false, "moving", "State: a point to point motion is running"))
    , p_following(_init(false, "following", "State: the robot follows target"))
    , p_lastSucceeded(_init(false, "lastSucceeded", "State: the last point to point motion reached its target"))
    , p_measuredForce(_init(Vec3d(0, 0, 0), "measured_force", "Force measured at the tool (N), in the world of Assist (orientation of base_orientation)"))
    , p_measuredTorque(_init(Vec3d(0, 0, 0), "measured_torque", "Torque measured at the tool (N.m), in the world of Assist"))
    , p_zeroForceOnFollow(_init(true, "zero_force_on_follow", "Zero the force sensor when the following starts"))
    , m_shared(std::make_shared<UrRobotShared>())
    , m_motionShared(std::make_shared<UrMotionShared>())
    {
        addInputModification({&l_target});
        initPanels();
        for (auto * p : {&p_active}) p->add_callback(std::bind(&UrRobot::configChanged, this));
        p_robotIp.add_callback(std::bind(&UrRobot::configChanged, this));
        p_scriptFile.add_callback(std::bind(&UrRobot::configChanged, this));
        p_programFile.add_callback(std::bind(&UrRobot::configChanged, this));
        p_continuous.add_callback(std::bind(&UrRobot::streamSettingsChanged, this));
        p_streamSpeed.add_callback(std::bind(&UrRobot::streamSettingsChanged, this));
        p_streamAcceleration.add_callback(std::bind(&UrRobot::streamSettingsChanged, this));
        p_streamRotSpeed.add_callback(std::bind(&UrRobot::streamSettingsChanged, this));
        p_relative.add_callback(std::bind(&UrRobot::streamSettingsChanged, this));
        p_positionOnly.add_callback(std::bind(&UrRobot::streamSettingsChanged, this));
        p_jointLimitRatio.add_callback(std::bind(&UrRobot::streamSettingsChanged, this));
    }

    ~UrRobot() override {
        m_shared->alive = false;
        m_motionShared->alive = false;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_stop = true;
        }
        m_dashboard.requestStop();
        cancelRunningMotion();
        m_wakeup.notify_all();
        m_shared->notify();
        if (m_thread.joinable()) m_thread.join();
        m_dashboard.join();
        m_shared->updateStatus([](UrRobotShared::Status & s) { s.blockActive = false; s.reachable = false; });
    }

    // the robot is handled in mm, the world of Assist is in cm
    double get_world_scale() const override { return p_scale.getValue() * 0.1; }
    const models::UR3E_ICube_RobotModel & get_model() const override { return m_model; }

    // display (GL thread): latest measures, thread safe
    UrRobotShared::Status getDisplayState() const { return m_shared->status(); }

    // Robot and Motion tabs of the inspector (plugin assist_robot_ur_imgui), main thread
    UrRobotShared & robotShared() const { return *m_shared; }
    UrMotionShared & motionShared() const { return *m_motionShared; }

protected:

    void on_validation(core::TaskEvent_TaskValidation *) override {
        configChanged();
        streamSettingsChanged();
        if (!m_thread.joinable()) m_thread = std::thread(&UrRobot::run, this);
        m_dashboard.start();
    }

    // sync: resume = start the continuous following (re-aligned on the tool), pause = stop it. Received in the thread
    // of the emitter (e.g. the haptic thread of Touch through a ButtonControl). The robot thread is not paused: it
    // keeps publishing end_effector and joints.
    void on_signal(haptics::HapticControl * ev) override {
        const bool resumed = ev->is_resumed();
        m_sync = resumed ? 1 : 0;
        if (resumed) {
            if (!m_continuous) std::cerr << "[UrRobot] sync ignored: select the continuous following mode" << std::endl;
            else startFollowing();
        } else if (m_following) {
            std::cout << "[UrRobot] sync paused: following stopped" << std::endl;
            pauseFollowing();
        }
    }

    // target modified (in the thread of the block that writes it, e.g. the haptic thread of Touch)
    void on_modification(core::TaskEvent_Modification *) override {
        if (l_target.isConnected()) {
            Pose target = toRobotFrame(l_target.getValue());
            std::lock_guard<std::mutex> lock(m_mutex);
            m_target = target;
            m_hasTarget = true;
        }
    }

private:
    models::UR3E_ICube_RobotModel m_model;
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

    // ---------------- state shared with the threads (m_mutex)
    std::mutex m_mutex;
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
    double m_startTolerance = 5.0, m_startRotTolerance = 5.0;
    std::shared_ptr<urcl::InstructionExecutor> m_executor;
    std::thread m_motionThread;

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
    std::atomic<int> m_sync{-1};      // last sync: -1 none, 0 pause, 1 resume
    std::atomic<double> m_jointLimitRatio{0.5};
    std::string m_followWarning;      // m_mutex

    // tabs of the inspector
    std::shared_ptr<UrRobotShared> m_shared;
    std::shared_ptr<UrMotionShared> m_motionShared;
    UrDashboard m_dashboard{m_shared};

    // ================================================================ main thread

    void initPanels() {
        m_shared->alive = true;
        m_shared->active = &p_active;

        UrMotionShared & s = *m_motionShared;
        s.alive = true;
        s.active = &p_active; s.robotIp = &p_robotIp; s.scriptFile = &p_scriptFile;
        s.continuous = &p_continuous; s.linear = &p_linear;
        s.jointSpeed = &p_jointSpeed; s.jointAcceleration = &p_jointAcceleration;
        s.toolSpeed = &p_toolSpeed; s.toolAcceleration = &p_toolAcceleration;
        s.streamSpeed = &p_streamSpeed; s.streamAcceleration = &p_streamAcceleration; s.streamRotSpeed = &p_streamRotSpeed;
        s.startTolerance = &p_startTolerance; s.startRotTolerance = &p_startRotTolerance;
        s.relative = &p_relative; s.positionOnly = &p_positionOnly;
        s.jointLimitRatio = &p_jointLimitRatio; s.maxJointLimitRatio = MAX_JOINT_LIMIT_RATIO;
        s.warning = [this]() { std::lock_guard<std::mutex> lock(m_mutex); return m_followWarning; };
        s.sync = [this]() { return m_sync.load(); };
        s.targetPose = &l_target;
        s.ready = [this]() { refreshState(); return m_ready.load(); };
        s.moving = [this]() { return m_moving.load(); };
        s.following = [this]() { return m_following.load(); };
        s.lastSucceeded = [this]() { return m_lastSucceeded.load(); };
        s.maxJointSpeed = MAX_JOINT_SPEED; s.maxToolSpeed = MAX_TOOL_SPEED; s.maxToolAcceleration = MAX_TOOL_ACCELERATION;
        s.maxStreamSpeed = MAX_TOOL_SPEED; s.maxStreamAcceleration = MAX_TOOL_ACCELERATION; s.maxStreamRotSpeed = MAX_ROT_SPEED;
        s.maxStartTolerance = MAX_START_TOLERANCE; s.maxStartRotTolerance = MAX_START_ROT_TOLERANCE;
        s.go = [this]() { go(); };
        s.stop = [this]() { stopMotion(); };
        s.zeroForceOnFollow = &p_zeroForceOnFollow;
        s.zeroForce = [this]() { m_zeroForce = true; };
    }

    // copies the state of the threads into the hidden parameters (main thread)
    void refreshState() {
        auto set = [](Params<bool> & p, bool v) { if (p.getValue() != v) p.setValue(v); };
        set(p_connected, m_receiving);
        set(p_ready, m_ready);
        set(p_moving, m_moving);
        set(p_following, m_following);
        set(p_lastSucceeded, m_lastSucceeded);
    }

    // frame of end_effector (base_position, base_orientation, tool_orientation, scale) -> robot base frame
    Pose toRobotFrame(const Rigid & world) const {
        const double scale = get_world_scale();
        const Quat base = get_world_base_orientation();
        Pose p;
        // inverse of EndEffectorProvider::set_local_end_effector: world = base_position + base * (scale * p)
        p.position = base.inverseRotate(world.getCenter() - get_world_base_position()) / scale;
        p.orientation = base.inverse() * world.getOrientation() * get_world_tool_orientation().inverse();
        p.orientation.normalize();
        return p;
    }

    static urcl::Pose toUrPose(const Pose & p) {
        const Vec3d r = p.orientation.quatToRotationVector();
        return urcl::Pose(p.position[0] * 0.001, p.position[1] * 0.001, p.position[2] * 0.001, r[0], r[1], r[2]);
    }

    void configChanged() {
        Config config;
        config.active = p_active.getValue();
        config.ip = p_robotIp.getValue();
        config.script = p_scriptFile.getValue();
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
        if (!config.active) cancelRunningMotion();
        m_wakeup.notify_all();
    }

    void streamSettingsChanged() {
        m_continuous = p_continuous.getValue();
        m_streamSpeed = std::clamp(p_streamSpeed.getValue(), 0.0, MAX_TOOL_SPEED);
        m_streamAcceleration = std::clamp(p_streamAcceleration.getValue(), 0.0, MAX_TOOL_ACCELERATION);
        m_streamRotSpeed = std::clamp(p_streamRotSpeed.getValue(), 0.0, MAX_ROT_SPEED);
        m_relative = p_relative.getValue();
        m_positionOnly = p_positionOnly.getValue();
        m_jointLimitRatio = std::clamp(p_jointLimitRatio.getValue(), 0.01, MAX_JOINT_LIMIT_RATIO);
    }

    // Go of the Motion tab
    void go() {
        if (!m_ready) {
            std::cerr << "[UrRobot] Refused: not ready (active? External Control program running?)" << std::endl;
            return;
        }
        if (m_moving || m_following) {
            std::cerr << "[UrRobot] Refused: a motion is already running" << std::endl;
            return;
        }
        if (!l_target.isConnected()) {
            std::cerr << "[UrRobot] Refused: target is not connected" << std::endl;
            return;
        }
        const Pose target = toRobotFrame(l_target.getValue());

        if (p_continuous.getValue()) {
            startFollowing();
            return;
        } else {
            Motion motion;
            motion.linear = p_linear.getValue();
            motion.target = target;
            if (motion.linear) {
                motion.speed = std::clamp(p_toolSpeed.getValue(), 0.0, MAX_TOOL_SPEED) * 0.001;
                motion.acceleration = std::clamp(p_toolAcceleration.getValue(), 0.0, MAX_TOOL_ACCELERATION) * 0.001;
            } else {
                motion.speed = std::clamp(p_jointSpeed.getValue(), 0.0, MAX_JOINT_SPEED);
                motion.acceleration = std::max(p_jointAcceleration.getValue(), 0.0);
            }
            if (motion.speed <= 0.0 || motion.acceleration <= 0.0) {
                std::cerr << "[UrRobot] Motion refused: speed and acceleration must be positive" << std::endl;
                return;
            }
            std::lock_guard<std::mutex> lock(m_mutex);
            m_motion = motion;
            m_hasMotion = true;
            m_moving = true;
        }
        m_wakeup.notify_all();
    }

    // following requested by the Motion tab (Go) or by sync (any thread)
    void startFollowing() {
        if (!m_ready) {
            std::cerr << "[UrRobot] Following refused: not ready (active? External Control program running?)" << std::endl;
            return;
        }
        if (m_moving || m_following) return;
        if (!l_target.isConnected()) {
            std::cerr << "[UrRobot] Following refused: target is not connected" << std::endl;
            return;
        }
        if (m_streamSpeed <= 0.0 || m_streamAcceleration <= 0.0 || m_streamRotSpeed <= 0.0) {
            std::cerr << "[UrRobot] Following refused: speeds and acceleration must be positive" << std::endl;
            return;
        }
        const Pose target = toRobotFrame(l_target.getValue());
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_target = target;
            m_hasTarget = true;
            m_startTolerance = std::clamp(p_startTolerance.getValue(), 0.0, MAX_START_TOLERANCE);
            m_startRotTolerance = std::clamp(p_startRotTolerance.getValue(), 0.0, MAX_START_ROT_TOLERANCE);
            m_followRequested = true;
            m_following = true;
        }
        m_wakeup.notify_all();
    }

    // pause of sync: stops the following only (a point to point motion keeps running)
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

    // ================================================================ robot thread

    // writes the Assist data
    void writeData(const urcl::vector6d_t & q, const Pose & tcp, const urcl::vector6d_t & wrench) {
        auto & joints = d_joints.beginEdit();
        joints.assign(q.begin(), q.end());
        d_joints.endEdit();
        set_local_end_effector(tcp.position, tcp.orientation);
        // force sensor (robot base frame) -> world of Assist: rotation only, the units stay N and N.m
        const Quatd base = get_world_base_orientation();
        p_measuredForce.setValue(base.rotate(Vec3d(wrench[0], wrench[1], wrench[2])));
        p_measuredTorque.setValue(base.rotate(Vec3d(wrench[3], wrench[4], wrench[5])));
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

    // state of the robot thread (used only by this thread)
    Ik m_ik{m_model};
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

    // requests of the main thread, read once per cycle
    struct Requests {
        bool followRequested = false;
        double startTolerance = 0.0, startRotTolerance = 0.0;
        Pose target;
        bool hasTarget = false;
    };

    // measures of one package from the robot
    struct Measures {
        urcl::vector6d_t q{}, tcp{}, force{};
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
            if (m_isFollowing) followCycle(r);
            if (m_zeroForce.exchange(false)) zeroForceSensor();

            // Assist data
            writeData(m.q, m.current, m.force);
        }
        disconnectRobot();
    }

    void stopFollowing() {
        if (m_isFollowing && m_driver)
            m_driver->writeJointCommand(urcl::vector6d_t{}, urcl::comm::ControlMode::MODE_IDLE, urcl::RobotReceiveTimeout::off());
        if (m_isFollowing) std::cout << "[UrRobot] Following stopped" << std::endl;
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
            m_motionThread = std::thread(&UrRobot::runMotions, this, executor);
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
            if (p_zeroForceOnFollow.getValue()) m_zeroForce = true;
            std::cout << "[UrRobot] Following target (" << (relative ? "relative" : "absolute") << ", "
                      << (positionOnly ? "position only" : "position and orientation") << ")" << std::endl;
        }
    }

    void followCycle(const Requests & r) {
        const Pose & target = r.target;
        if (m_followStop || !m_continuous || !m_programConnected) {
            if (!m_programConnected) std::cerr << "[UrRobot] External Control program stopped during the following" << std::endl;
            stopFollowing();
        } else {
            m_follower.step(m_offset.apply(target), m_streamSpeed, m_streamAcceleration, m_streamRotSpeed);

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
            if (!m_driver->writeJointCommand(command, urcl::comm::ControlMode::MODE_SERVOJ,
                                           urcl::RobotReceiveTimeout::millisec(STREAM_TIMEOUT_MS))) {
                std::cerr << "[UrRobot] Cannot send the command, following stopped" << std::endl;
                stopFollowing();
            }
        }
    }

    // zero of the force sensor (needs the External Control program)
    void zeroForceSensor() {
        if (!m_programConnected) std::cerr << "[UrRobot] Zero of the force sensor refused: External Control program not running" << std::endl;
        else if (m_driver->zeroFTSensor()) std::cout << "[UrRobot] Force sensor zeroed" << std::endl;
        else std::cerr << "[UrRobot] Zero of the force sensor failed" << std::endl;
    }
};

} // namespace assist::robot::ur
