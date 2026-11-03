#pragma once

#include <assist/core/model/tasks/TaskInputs.h>
#include <assist/core/type/Vec.h>
#include <assist/core/type/RigidTypes.h>
#include <assist/robot/ur/UrRobotShared.h>
#include <assist/robot/ur/UrMotionShared.h>
#include <assist/robot/ur/UrController.h>
#include <assist/robot/ur/UrDashboard.h>
#include <assist/robot/models/UR3E_ICube_Robot.h>
#include <assist/robot/Robot.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <iostream>
#include <memory>
#include <string>

// URScript installed with ur_client_library, found by CMake
#ifndef UR_CLIENT_LIBRARY_SCRIPT
#define UR_CLIENT_LIBRARY_SCRIPT "external_control.urscript"
#endif

namespace assist::robot::ur {

/*!
* \class UrRobot
* \brief Universal Robots arm driven from Assist (ur_client_library), driven by `target` and `follow`.
* Documentation of the block: UrRobot.cpp.
*/
class UrRobot : public core::TaskInput_OnModification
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
    static constexpr double MAX_JOINT_LIMIT_RATIO = 0.9;    // fraction of the joint limits of the robot

    // ---------------- pins (besides end_effector from Robot)
    DataLinkIn<Rigid> l_target;

    // ---------------- configuration (hidden parameters, set on the tabs)
    Params<bool> p_active;
    Params<std::string> p_robotIp;
    Params<std::string> p_scriptFile;
    Params<std::string> p_programFile;
    Params<bool> p_follow;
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
    : l_target(_init("target", "Pose of the tool to reach, in the frame of end_effector"))
    , p_active(_init(false, "active", "Take the control of the robot (ports for the External Control program)"))
    , p_robotIp(_init(std::string("10.0.10.101"), "robot_ip", "IP address of the robot controller"))
    , p_scriptFile(_init(std::string(UR_CLIENT_LIBRARY_SCRIPT), "script_file", "URScript sent to the External Control program"))
    , p_programFile(_init(std::string("external_control.urp"), "program_file", "Program loaded by Play (saved on the robot)"))
    , p_follow(_init(false, "follow", "false -> true: start the continuous following, true -> false: stop it (linkable, for instance to a button of the stylus)"))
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
        p_follow.add_callback(std::bind(&UrRobot::followChanged, this));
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
        m_controller.requestStop();
        m_dashboard.requestStop();
        m_controller.join();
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
        m_controller.start();
        m_dashboard.start();
    }

    // target modified (in the thread of the block that writes it, e.g. the haptic thread of Touch)
    void on_modification(core::TaskEvent_Modification *) override {
        if (l_target.isConnected()) m_controller.setTarget(toRobotFrame(l_target.getValue()));
    }

private:
    models::UR3E_ICube_RobotModel m_model;
    std::atomic<bool> m_follow{false};   // last value of follow: only a change acts, a scene saved with true does not start

    // tabs of the inspector
    std::shared_ptr<UrRobotShared> m_shared;
    std::shared_ptr<UrMotionShared> m_motionShared;
    UrDashboard m_dashboard{m_shared};
    UrController m_controller{m_model, m_shared,
        [this](const Joints & q, const Pose & tcp, const Joints & wrench) { writeData(q, tcp, wrench); }};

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
        s.warning = [this]() { return m_controller.warning(); };
        s.follow = &p_follow;
        s.targetPose = &l_target;
        s.ready = [this]() { refreshState(); return m_controller.ready(); };
        s.moving = [this]() { return m_controller.moving(); };
        s.following = [this]() { return m_controller.following(); };
        s.lastSucceeded = [this]() { return m_controller.lastSucceeded(); };
        s.maxJointSpeed = MAX_JOINT_SPEED; s.maxToolSpeed = MAX_TOOL_SPEED; s.maxToolAcceleration = MAX_TOOL_ACCELERATION;
        s.maxStreamSpeed = MAX_TOOL_SPEED; s.maxStreamAcceleration = MAX_TOOL_ACCELERATION; s.maxStreamRotSpeed = MAX_ROT_SPEED;
        s.maxStartTolerance = MAX_START_TOLERANCE; s.maxStartRotTolerance = MAX_START_ROT_TOLERANCE;
        s.go = [this]() { go(); };
        s.stop = [this]() { m_controller.stopMotion(); };
        s.zeroForceOnFollow = &p_zeroForceOnFollow;
        s.zeroForce = [this]() { m_controller.requestZeroForce(); };
    }

    // copies the state of the threads into the hidden parameters (main thread)
    void refreshState() {
        auto set = [](Params<bool> & p, bool v) { if (p.getValue() != v) p.setValue(v); };
        set(p_connected, m_controller.receiving());
        set(p_ready, m_controller.ready());
        set(p_moving, m_controller.moving());
        set(p_following, m_controller.following());
        set(p_lastSucceeded, m_controller.lastSucceeded());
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

    void configChanged() {
        UrController::Config config;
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
        m_controller.setConfig(config);
    }

    void streamSettingsChanged() {
        UrController::StreamSettings settings;
        settings.continuous = p_continuous.getValue();
        settings.speed = std::clamp(p_streamSpeed.getValue(), 0.0, MAX_TOOL_SPEED);
        settings.acceleration = std::clamp(p_streamAcceleration.getValue(), 0.0, MAX_TOOL_ACCELERATION);
        settings.rotSpeed = std::clamp(p_streamRotSpeed.getValue(), 0.0, MAX_ROT_SPEED);
        settings.relative = p_relative.getValue();
        settings.positionOnly = p_positionOnly.getValue();
        settings.jointLimitRatio = std::clamp(p_jointLimitRatio.getValue(), 0.01, MAX_JOINT_LIMIT_RATIO);
        m_controller.setStreamSettings(settings);
    }

    // Go of the Motion tab
    void go() {
        if (!m_controller.ready()) {
            std::cerr << "[UrRobot] Refused: not ready (active? External Control program running?)" << std::endl;
            return;
        }
        if (m_controller.moving() || m_controller.following()) {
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
            UrController::Motion motion;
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
            m_controller.requestMotion(motion);
        }
    }

    // follow modified (in the thread of the block that writes it, e.g. the haptic thread of Touch)
    void followChanged() {
        const bool follow = p_follow.getValue();
        if (m_follow.exchange(follow) == follow) return;
        if (follow) {
            if (!m_controller.continuous()) std::cerr << "[UrRobot] follow ignored: select the continuous following mode" << std::endl;
            else startFollowing();
        } else if (m_controller.following()) {
            std::cout << "[UrRobot] follow false: following stopped" << std::endl;
            m_controller.pauseFollowing();
        }
    }

    // following requested by the Motion tab (Go) or by follow (any thread)
    void startFollowing() {
        if (!m_controller.ready()) {
            std::cerr << "[UrRobot] Following refused: not ready (active? External Control program running?)" << std::endl;
            return;
        }
        if (m_controller.moving() || m_controller.following()) return;
        if (!l_target.isConnected()) {
            std::cerr << "[UrRobot] Following refused: target is not connected" << std::endl;
            return;
        }
        if (!m_controller.streamValid()) {
            std::cerr << "[UrRobot] Following refused: speeds and acceleration must be positive" << std::endl;
            return;
        }
        m_controller.requestFollowing(toRobotFrame(l_target.getValue()),
                                      std::clamp(p_startTolerance.getValue(), 0.0, MAX_START_TOLERANCE),
                                      std::clamp(p_startRotTolerance.getValue(), 0.0, MAX_START_ROT_TOLERANCE),
                                      p_zeroForceOnFollow.getValue());
    }

    // ================================================================ robot thread

    // writes the Assist data
    void writeData(const Joints & q, const Pose & tcp, const Joints & wrench) {
        auto & joints = d_joints.beginEdit();
        joints.assign(q.begin(), q.end());
        d_joints.endEdit();
        set_local_end_effector(tcp.position, tcp.orientation);
        // force sensor (robot base frame) -> world of Assist: rotation only, the units stay N and N.m
        const Quatd base = get_world_base_orientation();
        p_measuredForce.setValue(base.rotate(Vec3d(wrench[0], wrench[1], wrench[2])));
        p_measuredTorque.setValue(base.rotate(Vec3d(wrench[3], wrench[4], wrench[5])));
    }

};

} // namespace assist::robot::ur
