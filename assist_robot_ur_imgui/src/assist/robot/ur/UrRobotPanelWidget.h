#pragma once

#include <assist/robot/ur/UrRobotPanel.h>
#include <assist/visual/widget/WidgetData.h>

#include <cmath>
#include <string>

namespace assist::robot::ur {

/*!
* \brief Control panel of a Universal Robots arm: connection, measures, control mode, state of the arm and of the
* program, and the buttons allowed in the current state (a disabled button explains why in its tooltip)
*/
class UrRobotPanelWidget : public visual::TBaseWidgetData<UrRobotPanel> {
public:

    UrRobotPanelWidget(core::Base * d)
    : TBaseWidgetData<UrRobotPanel>(d) {}

    unsigned getMinimumHeight() override { return 520; }

    void draw(float /*width*/, float /*height*/) override {
        const UrRobotPanel * panel = getValue();
        if (!panel || !panel->shared()) {
            ImGui::TextColored(GREY, "Not connected to a UrRobot block");
            return;
        }
        UrRobotShared & shared = *panel->shared();
        const UrRobotShared::Status s = shared.status();
        using C = UrRobotShared::Command;

        // ---------------- connection
        ImGui::SeparatorText("Connection");
        bool active = shared.active->getValue();
        if (ImGui::Checkbox("Active", &active)) {
            shared.active->setValue(active);
            visual::notify_user_data_edit(shared.active);
        }
        ImGui::SetItemTooltip("Connects to the robot (reading and commands of this panel). Never moves the robot.");
        ImGui::SameLine(0, 20);
        ImGui::Text("Robot %s", s.robotIp.c_str());
        if (active) {
            const bool rtde = shared.rtdeConnected->getValue();
            ImGui::Text("Measures (RTDE)  :");
            ImGui::SameLine();
            ImGui::TextColored(rtde ? GREEN : RED, rtde ? "RECEIVING" : "NO DATA");
            if (!rtde) ImGui::SetItemTooltip("Check the network, or connect a RTScheduler to the signal input of UrRobot");
            ImGui::Text("Dashboard        :");
            ImGui::SameLine();
            ImGui::TextColored(s.reachable ? GREEN : RED, s.reachable ? "CONNECTED" : "UNREACHABLE");
        } else {
            ImGui::TextColored(GREY, "Inactive: check Active to connect");
        }

        const bool online = s.blockActive && s.reachable;
        const bool remote = online && s.remoteControl;
        const bool running = s.robotMode == "RUNNING";
        const bool safetyNormal = s.safetyStatus == "NORMAL";
        const bool playing = s.programState == "PLAYING";
        const bool paused = s.programState == "PAUSED";
        const char * offline = "The robot is not reachable";
        const char * local = "Refused by the robot in local mode: select Remote Control on the teach pendant";

        // ---------------- control mode
        ImGui::SeparatorText("Control mode");
        if (!online) {
            ImGui::TextColored(GREY, "unknown");
        } else if (remote) {
            badge("REMOTE CONTROL", GREEN);
            ImGui::SameLine();
            ImGui::TextWrapped("Assist controls the robot. The teach pendant cannot start programs (emergency stop still active).");
        } else {
            badge("LOCAL", ORANGE);
            ImGui::SameLine();
            ImGui::TextWrapped("The teach pendant controls the robot: Assist can only stop the program and power off. "
                               "To control everything from Assist: teach pendant, top right, Remote Control.");
        }

        // ---------------- measures
        if (active && shared.rtdeConnected->getValue()) drawMeasures(shared);

        // ---------------- arm
        ImGui::SeparatorText("Arm");
        ImGui::Text("State :");
        ImGui::SameLine();
        if (!online) ImGui::TextColored(GREY, "unknown");
        else if (running) ImGui::TextColored(GREEN, "RUNNING (powered, brakes released)");
        else if (s.robotMode == "IDLE") ImGui::TextColored(ORANGE, "IDLE (powered, brakes engaged)");
        else if (s.robotMode == "POWER_OFF") ImGui::TextColored(GREY, "POWER OFF");
        else ImGui::TextColored(ORANGE, "%s", s.robotMode.c_str());

        ImGui::Text("Safety:");
        ImGui::SameLine();
        if (!online) ImGui::TextColored(GREY, "unknown");
        else if (safetyNormal) ImGui::TextColored(GREEN, "NORMAL");
        else ImGui::TextColored(RED, "%s", s.safetyStatus.c_str());

        const bool canPowerOn = remote && !running && safetyNormal && (s.robotMode == "POWER_OFF" || s.robotMode == "IDLE");
        if (action("Power on + release brakes", canPowerOn && !s.busy,
                   !online ? offline : !remote ? local : running ? "Already powered and running"
                   : !safetyNormal ? "Clear the safety stop first" : s.busy ? "A command is running" : "",
                   "Powers the arm on, then releases the brakes (up to 20 s)"))
            shared.request(C::PowerOn);
        ImGui::SameLine();
        const bool canPowerOff = online && s.robotMode != "POWER_OFF";
        if (action("Power off", canPowerOff && !s.busy,
                   !online ? offline : s.busy ? "A command is running" : "Already powered off",
                   "Powers the arm off (allowed in local mode)"))
            shared.request(C::PowerOff);

        // ---------------- program
        ImGui::SeparatorText("Program");
        ImGui::Text("State :");
        ImGui::SameLine();
        if (!online) ImGui::TextColored(GREY, "unknown");
        else if (playing) ImGui::TextColored(GREEN, "PLAYING");
        else if (paused) ImGui::TextColored(ORANGE, "PAUSED");
        else ImGui::TextColored(GREY, "%s", s.programState.empty() ? "unknown" : s.programState.c_str());
        ImGui::Text("Loaded: %s", online ? s.loadedProgram.c_str() : "unknown");
        ImGui::Text("Play  : %s", s.programFile.empty() ? "(program already loaded)" : s.programFile.c_str());
        ImGui::SetItemTooltip("Parameter program_file of UrRobot: loaded before playing if needed");

        const bool canPlay = remote && running && safetyNormal && !playing;
        if (action("Play", canPlay && !s.busy,
                   !online ? offline : !remote ? local : !running ? "Power on the arm first"
                   : !safetyNormal ? "Clear the safety stop first" : playing ? "Already playing" : "A command is running",
                   "Loads the program if needed, then plays it (External Control: activate UrMove first)"))
            shared.request(C::Play);
        ImGui::SameLine();
        if (action("Stop", (playing || paused) && online && !s.busy,
                   !online ? offline : s.busy ? "A command is running" : "No program running",
                   "Stops the program (allowed in local mode)"))
            shared.request(C::Stop);
        ImGui::SameLine();
        if (action("Restart", remote && running && playing && !s.busy,
                   !online ? offline : !remote ? local : !playing ? "No program running, use Play" : "A command is running",
                   "Stop then Play: to reconnect External Control after restarting Assist"))
            shared.request(C::Restart);

        // ---------------- safety
        if (online && !safetyNormal) {
            ImGui::SeparatorText("Safety stop");
            ImGui::TextWrapped("Check the cause around the robot before unlocking.");
            if (action("Unlock protective stop", remote && s.safetyStatus == "PROTECTIVE_STOP" && !s.busy,
                       !remote ? local : s.safetyStatus != "PROTECTIVE_STOP" ? "Not a protective stop: see the teach pendant" : "A command is running",
                       "Unlocks the protective stop"))
                shared.request(C::UnlockProtectiveStop);
            ImGui::SameLine();
            if (action("Close safety popup", remote && !s.busy, !remote ? local : "A command is running",
                       "Closes the safety popup of the teach pendant"))
                shared.request(C::CloseSafetyPopup);
        }

        // ---------------- last command
        ImGui::SeparatorText("Last command");
        if (s.lastCommand.empty()) ImGui::TextColored(GREY, "none");
        else if (s.busy) ImGui::TextColored(ORANGE, "%s: running...", s.lastCommand.c_str());
        else ImGui::TextColored(s.lastSucceeded ? GREEN : RED, "%s: %s", s.lastCommand.c_str(), s.lastAnswer.c_str());
    }

private:
    static constexpr ImVec4 GREEN{0.30f, 0.80f, 0.35f, 1.0f};
    static constexpr ImVec4 ORANGE{1.00f, 0.62f, 0.15f, 1.0f};
    static constexpr ImVec4 RED{0.95f, 0.30f, 0.25f, 1.0f};
    static constexpr ImVec4 GREY{0.60f, 0.60f, 0.60f, 1.0f};

    static constexpr double RAD_TO_DEG = 180.0 / M_PI;

    static void drawMeasures(UrRobotShared & shared) {
        static const char * names[6] = {"Base", "Shoulder", "Elbow", "Wrist 1", "Wrist 2", "Wrist 3"};
        ImGui::SeparatorText("Measures");
        const RobotJoints & q = shared.joints->getValue();
        if (q.size() == 6 && ImGui::BeginTable("joints", 6, ImGuiTableFlags_Borders | ImGuiTableFlags_SizingStretchSame)) {
            for (unsigned i = 0; i < 6; i++) ImGui::TableSetupColumn(names[i]);
            ImGui::TableHeadersRow();
            ImGui::TableNextRow();
            for (unsigned i = 0; i < 6; i++) {
                ImGui::TableSetColumnIndex(i);
                ImGui::Text("%.2f deg", q[i] * RAD_TO_DEG);
                ImGui::SetItemTooltip("%.4f rad", q[i]);
            }
            ImGui::EndTable();
        }
        const Rigid & pose = shared.tcpPose->getValue();
        const auto & c = pose.getCenter();
        const auto r = pose.getOrientation().quatToRotationVector();
        const double angle = std::sqrt(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]);
        ImGui::Text("Tool  : x %.1f  y %.1f  z %.1f mm", c[0], c[1], c[2]);
        ImGui::SetItemTooltip("Tool pose in the base frame of the robot (output tcpPose)");
        ImGui::Text("        rotation %.1f deg around (%.3f, %.3f, %.3f)", angle * RAD_TO_DEG,
                    angle > 1e-9 ? r[0] / angle : 0.0, angle > 1e-9 ? r[1] / angle : 0.0, angle > 1e-9 ? r[2] / angle : 1.0);
        const Vec6d & w = shared.wrench->getValue();
        ImGui::Text("Force : %.1f  %.1f  %.1f N   torque: %.2f  %.2f  %.2f N.m", w[0], w[1], w[2], w[3], w[4], w[5]);
        ImGui::SetItemTooltip("Force and torque measured at the tool (output wrench)");
    }

    static void badge(const char * text, const ImVec4 & color) {
        ImGui::PushStyleColor(ImGuiCol_Button, color);
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, color);
        ImGui::PushStyleColor(ImGuiCol_ButtonActive, color);
        ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0, 0, 0, 1));
        ImGui::SmallButton(text);
        ImGui::PopStyleColor(4);
    }

    // button enabled only if the command is allowed now; the tooltip says what it does or why it is disabled
    static bool action(const char * label, bool enabled, const char * whyDisabled, const char * what) {
        ImGui::BeginDisabled(!enabled);
        const bool clicked = ImGui::Button(label);
        ImGui::EndDisabled();
        ImGui::SetItemTooltip("%s", enabled ? what : whyDisabled);
        return clicked && enabled;
    }
};

} // namespace assist::robot::ur
