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

    // ---------------- following (linkable)
    Params<bool> p_follow;

    // ---------------- measures of the force sensor (hidden parameters, linkable; robot thread)
    Params<Vec3d> p_measuredForce;
    Params<Vec3d> p_measuredTorque;
    Params<bool> p_zeroForceOnFollow;

    UrRobot()
    : l_target(_init("target", "Pose of the tool to reach, in the frame of end_effector"))
    , p_follow(_init(false, "follow", "false -> true: start the continuous following, true -> false: stop it (linkable, for instance to a button of the stylus)"))
    , p_measuredForce(_init(Vec3d(0, 0, 0), "measured_force", "Force measured at the tool (N), in the world of Assist (orientation of base_orientation)"))
    , p_measuredTorque(_init(Vec3d(0, 0, 0), "measured_torque", "Torque measured at the tool (N.m), in the world of Assist"))
    , p_zeroForceOnFollow(_init(true, "zero_force_on_follow", "Zero the force sensor when the following starts"))
    , m_shared(std::make_shared<UrRobotShared>())
    , m_motionShared(std::make_shared<UrMotionShared>())
    {
        addInputModification({&l_target});
        initPanels();
        p_follow.add_callback(std::bind(&UrRobot::followChanged, this));
        for (auto * p : {&m_active}) p->onChange = std::bind(&UrRobot::configChanged, this);
        m_robotIp.onChange = std::bind(&UrRobot::configChanged, this);
        m_scriptFile.onChange = std::bind(&UrRobot::configChanged, this);
        m_programFile.onChange = std::bind(&UrRobot::configChanged, this);
        for (auto * p : {&m_continuous, &m_relative, &m_positionOnly}) p->onChange = std::bind(&UrRobot::streamSettingsChanged, this);
        for (auto * p : {&m_streamSpeed, &m_streamAcceleration, &m_streamRotSpeed, &m_jointLimitRatio}) p->onChange = std::bind(&UrRobot::streamSettingsChanged, this);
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

    void on_signal(core::RTEvent*) override {}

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

    // ---------------- settings, changed on the tabs (no pin, not saved in the scene)
    Setting<bool> m_active{false};
    Setting<std::string> m_robotIp{std::string("10.0.10.101")};
    Setting<std::string> m_scriptFile{std::string(UR_CLIENT_LIBRARY_SCRIPT)};
    Setting<std::string> m_programFile{std::string("external_control.urp")};
    Setting<bool> m_continuous{false};
    Setting<bool> m_linear{false};
    Setting<double> m_jointSpeed{0.2};
    Setting<double> m_jointAcceleration{0.5};
    Setting<double> m_toolSpeed{20.0};
    Setting<double> m_toolAcceleration{100.0};
    Setting<double> m_streamSpeed{30.0};
    Setting<double> m_streamAcceleration{200.0};
    Setting<double> m_streamRotSpeed{20.0};
    Setting<double> m_startTolerance{5.0};
    Setting<double> m_startRotTolerance{5.0};
    Setting<bool> m_relative{true};
    Setting<bool> m_positionOnly{true};
    Setting<double> m_jointLimitRatio{0.5};

    // tabs of the inspector
    std::shared_ptr<UrRobotShared> m_shared;
    std::shared_ptr<UrMotionShared> m_motionShared;
    UrDashboard m_dashboard{m_shared};
    UrController m_controller{m_model, m_shared,
        [this](const Joints & q, const Pose & tcp, const Joints & wrench) { writeData(q, tcp, wrench); }};

    // ================================================================ main thread

    void initPanels() {
        m_shared->alive = true;
        m_shared->active = &m_active;

        UrMotionShared & s = *m_motionShared;
        s.alive = true;
        s.active = &m_active; s.robotIp = &m_robotIp; s.scriptFile = &m_scriptFile;
        s.continuous = &m_continuous; s.linear = &m_linear;
        s.jointSpeed = &m_jointSpeed; s.jointAcceleration = &m_jointAcceleration;
        s.toolSpeed = &m_toolSpeed; s.toolAcceleration = &m_toolAcceleration;
        s.streamSpeed = &m_streamSpeed; s.streamAcceleration = &m_streamAcceleration; s.streamRotSpeed = &m_streamRotSpeed;
        s.startTolerance = &m_startTolerance; s.startRotTolerance = &m_startRotTolerance;
        s.relative = &m_relative; s.positionOnly = &m_positionOnly;
        s.jointLimitRatio = &m_jointLimitRatio; s.maxJointLimitRatio = MAX_JOINT_LIMIT_RATIO;
        s.warning = [this]() { return m_controller.warning(); };
        s.follow = &p_follow;
        s.targetPose = &l_target;
        s.ready = [this]() { return m_controller.ready(); };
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

    // frame of end_effector (base_position, base_orientation, tool_orientation, scale) -> robot base frame
    Pose toRobotFrame(const Rigid & world) const {
        const double scale = get_world_scale();
        const Quat base = get_world_base_orientation();
        Pose p;
        // inverse of EndEffectorProvider::transform_end_effector: world = base_position + base * (scale * p)
        p.position = base.inverseRotate(world.getCenter() - get_world_base_position()) / scale;
        p.orientation = base.inverse() * world.getOrientation() * get_world_tool_orientation().inverse();
        p.orientation.normalize();
        return p;
    }

    void configChanged() {
        UrController::Config config;
        config.active = m_active.getValue();
        config.ip = m_robotIp.getValue();
        config.script = m_scriptFile.getValue();
        const std::string program = m_programFile.getValue();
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
        settings.continuous = m_continuous.getValue();
        settings.speed = std::clamp(m_streamSpeed.getValue(), 0.0, MAX_TOOL_SPEED);
        settings.acceleration = std::clamp(m_streamAcceleration.getValue(), 0.0, MAX_TOOL_ACCELERATION);
        settings.rotSpeed = std::clamp(m_streamRotSpeed.getValue(), 0.0, MAX_ROT_SPEED);
        settings.relative = m_relative.getValue();
        settings.positionOnly = m_positionOnly.getValue();
        settings.jointLimitRatio = std::clamp(m_jointLimitRatio.getValue(), 0.01, MAX_JOINT_LIMIT_RATIO);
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

        if (m_continuous.getValue()) {
            startFollowing();
            return;
        } else {
            UrController::Motion motion;
            motion.linear = m_linear.getValue();
            motion.target = target;
            if (motion.linear) {
                motion.speed = std::clamp(m_toolSpeed.getValue(), 0.0, MAX_TOOL_SPEED) * 0.001;
                motion.acceleration = std::clamp(m_toolAcceleration.getValue(), 0.0, MAX_TOOL_ACCELERATION) * 0.001;
            } else {
                motion.speed = std::clamp(m_jointSpeed.getValue(), 0.0, MAX_JOINT_SPEED);
                motion.acceleration = std::max(m_jointAcceleration.getValue(), 0.0);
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
                                      std::clamp(m_startTolerance.getValue(), 0.0, MAX_START_TOLERANCE),
                                      std::clamp(m_startRotTolerance.getValue(), 0.0, MAX_START_ROT_TOLERANCE),
                                      p_zeroForceOnFollow.getValue());
    }

    // ================================================================ robot thread

    // writes the Assist data
    void writeData(const Joints & q, const Pose & tcp, const Joints & wrench) {
        auto & joints = d_joints.beginEdit();
        joints.assign(q.begin(), q.end());
        d_joints.endEdit();
        transform_end_effector(tcp.position, tcp.orientation);
        // force sensor (robot base frame) -> world of Assist: rotation only, the units stay N and N.m
        const Quatd base = get_world_base_orientation();
        p_measuredForce.setValue(base.rotate(Vec3d(wrench[0], wrench[1], wrench[2])));
        p_measuredTorque.setValue(base.rotate(Vec3d(wrench[3], wrench[4], wrench[5])));
    }

};

} // namespace assist::robot::ur
