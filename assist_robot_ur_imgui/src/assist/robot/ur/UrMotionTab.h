#pragma once

#include <assist/robot/ur/UrMotionShared.h>
#include <assist/visual/widget/WidgetData.h>
#include <imgui.h>

#include <cmath>
#include <string>
#include <unordered_map>
#include <vector>

namespace assist::robot::ur {

/*!
* \brief Motion tab of the inspector of a UrRobot: state, mode, speeds, target, go and stop
*/
class UrMotionTab {
public:
    static void draw(UrMotionShared & shared) {
        if (!shared.alive) return;
        UrMotionShared * s = &shared;

        const bool active = s->active->getValue();
        const bool ready = s->ready();
        const bool moving = s->moving();
        const bool following = s->following();
        const bool continuous = s->continuous->getValue();
        const bool linear = s->linear->getValue();

        // ---------------- state
        ImGui::SeparatorText("Robot control");
        bool a = active;
        if (ImGui::Checkbox("Active", &a)) set(s->active, a);
        ImGui::SetItemTooltip("Takes the control of the robot: opens the ports used by the External Control program");
        ImGui::SameLine(0, 20);
        if (!active) badge("INACTIVE", GREY);
        else if (following) badge("FOLLOWING", BLUE);
        else if (moving) badge("MOVING", BLUE);
        else if (ready) badge("READY", GREEN);
        else badge("WAITING FOR THE PROGRAM", ORANGE);
        if (active && !ready)
            ImGui::TextWrapped("Start External Control on the robot (Play or Restart on the robot panel).");

        // ---------------- mode
        ImGui::SeparatorText("Mode");
        ImGui::BeginDisabled(moving || following);
        if (ImGui::RadioButton("Point to point", !continuous)) set(s->continuous, false);
        ImGui::SetItemTooltip("One motion per Go, planned by the robot");
        ImGui::SameLine(0, 20);
        if (ImGui::RadioButton("Continuous following", continuous)) set(s->continuous, true);
        ImGui::SetItemTooltip("The robot follows the target in real time (500 Hz) until Stop");
        ImGui::EndDisabled();

        if (!continuous) {
            ImGui::BeginDisabled(moving);
            if (ImGui::RadioButton("moveJ: joints", !linear)) set(s->linear, false);
            ImGui::SetItemTooltip("Each joint goes to its target angle (curved tool path, no singularity)");
            ImGui::SameLine(0, 20);
            if (ImGui::RadioButton("moveL: straight line", linear)) set(s->linear, true);
            ImGui::SetItemTooltip("The tool goes in a straight line to the target pose");
            ImGui::EndDisabled();
        }

        // ---------------- speeds
        ImGui::SeparatorText("Speeds");
        if (!continuous && !linear) {
            slider("Speed##j", s->jointSpeed, 0.01, s->maxJointSpeed, "%.2f rad/s", RAD_TO_DEG, "deg/s",
                   "Speed of the leading joint");
            slider("Acceleration##j", s->jointAcceleration, 0.05, 3.0, "%.2f rad/s2", RAD_TO_DEG, "deg/s2",
                   "Acceleration of the leading joint");
        } else if (!continuous) {
            slider("Speed##l", s->toolSpeed, 1.0, s->maxToolSpeed, "%.0f mm/s", 0.0, "", "Speed of the tool");
            slider("Acceleration##l", s->toolAcceleration, 10.0, s->maxToolAcceleration, "%.0f mm/s2", 0.0, "", "Acceleration of the tool");
        } else {
            slider("Max speed##p", s->streamSpeed, 1.0, s->maxStreamSpeed, "%.0f mm/s", 0.0, "",
                   "Maximum speed of the tool on each axis: a jump of the target becomes a smooth motion at most at this speed");
            slider("Max acceleration##p", s->streamAcceleration, 10.0, s->maxStreamAcceleration, "%.0f mm/s2", 0.0, "",
                   "Maximum acceleration of the tool on each axis (the command brakes before the target)");
            slider("Max rotation speed##p", s->streamRotSpeed, 1.0, s->maxStreamRotSpeed, "%.0f deg/s", 0.0, "",
                   "Maximum rotation speed of the tool");
            if (s->relative) {
                ImGui::BeginDisabled(following);
                bool relative = s->relative->getValue();
                if (ImGui::Checkbox("Relative (re-align on the tool)", &relative)) set(s->relative, relative);
                ImGui::SetItemTooltip("At the start, the target is re-aligned on the tool: the robot then follows the displacements of the target, without jump");
                ImGui::SameLine(0, 20);
                bool positionOnly = s->positionOnly->getValue();
                if (ImGui::Checkbox("Position only", &positionOnly)) set(s->positionOnly, positionOnly);
                ImGui::SetItemTooltip("The orientation of the tool is kept, only the position follows the target");
                ImGui::EndDisabled();
            }
            if (!s->relative || !s->relative->getValue()) {
                slider("Start tolerance##p", s->startTolerance, 0.0, s->maxStartTolerance, "%.1f mm", 0.0, "",
                       "Absolute following refused if the target is further from the tool (do a point to point motion first)");
                if (!s->positionOnly || !s->positionOnly->getValue())
                    slider("Start rotation tolerance##p", s->startRotTolerance, 0.0, s->maxStartRotTolerance, "%.1f deg", 0.0, "",
                           "Absolute following refused if the target orientation differs more from the tool");
            }
            if (s->jointLimitRatio)
                slider("Joint limits##p", s->jointLimitRatio, 0.05, s->maxJointLimitRatio, "%.2f", 0.0, "",
                       "Fraction of the speed and acceleration limits of each joint of the robot used by the following (the robot slows down near singularities instead of stopping)");
            if (s->robotIk) {
                ImGui::BeginDisabled(following);
                bool robotIk = s->robotIk->getValue();
                if (ImGui::Checkbox("IK of the robot (test)", &robotIk)) set(s->robotIk, robotIk);
                ImGui::SetItemTooltip("MODE_POSE: the robot computes the joints. Joint limits above, margin and limit of the jumps of Assist are not applied. To test against the IK of Assist");
                ImGui::SameLine(0, 20);
                bool record = s->record->getValue();
                if (ImGui::Checkbox("Record", &record)) set(s->record, record);
                ImGui::SetItemTooltip("Writes ur_follow_*.csv in the home directory at the end of the following");
                ImGui::EndDisabled();
            }
            if (s->warning) {
                const std::string warning = s->warning();
                if (!warning.empty()) ImGui::TextColored(RED, "%s", warning.c_str());
            }
        }

        // ---------------- target
        ImGui::SeparatorText("Target");
        const bool targetOk = drawPose(s->targetPose);

        // ---------------- commands
        ImGui::Separator();
        const char * goLabel = continuous ? "START FOLLOWING" : (linear ? "GO (moveL)" : "GO (moveJ)");
        const char * why = !active ? "Check Active first"
                         : !ready ? "Start External Control on the robot first"
                         : (moving || following) ? "A motion is running: Stop first"
                         : !targetOk ? "The target is not connected or not valid" : "";
        const bool canGo = active && ready && !moving && !following && targetOk;
        const float buttonHeight = ImGui::GetFrameHeight() * 1.6f;

        ImGui::BeginDisabled(!canGo);
        colored(GREEN);
        if (ImGui::Button(goLabel, ImVec2(180, buttonHeight)) && canGo) s->go();
        ImGui::PopStyleColor(3);
        ImGui::EndDisabled();
        ImGui::SetItemTooltip("%s", canGo ? (continuous ? "Starts the following of target" : "Sends one motion to the target") : why);

        ImGui::SameLine();
        ImGui::BeginDisabled(!(moving || following));
        colored(RED);
        if (ImGui::Button("STOP", ImVec2(120, buttonHeight)) && (moving || following)) s->stop();
        ImGui::PopStyleColor(3);
        ImGui::EndDisabled();
        ImGui::SetItemTooltip("Cancels the motion or stops the following (the robot program keeps running)");

        if (!continuous) {
            const bool succeeded = s->lastSucceeded();
            ImGui::TextColored(succeeded ? GREEN : GREY, "Last motion: %s", succeeded ? "target reached" : "none or not completed");
        }

        // ---------------- connection
        // ---------------- force sensor
        ImGui::SeparatorText("Force sensor");
        if (s->zeroForceOnFollow) {
            bool zero = s->zeroForceOnFollow->getValue();
            if (ImGui::Checkbox("Zero at the start of the following", &zero)) set(s->zeroForceOnFollow, zero);
            ImGui::SetItemTooltip("Removes the drift of the sensor and the weight of the tool (orientation kept with Position only). Do not start the following in contact");
        }
        ImGui::SameLine(0, 20);
        ImGui::BeginDisabled(!(active && ready) || !s->zeroForce);
        if (ImGui::Button("Zero now") && s->zeroForce) s->zeroForce();
        ImGui::EndDisabled();
        ImGui::SetItemTooltip("%s", (active && ready) ? "Zeroes the force sensor (tool free, no contact)" : "Needs the External Control program running");

        if (ImGui::CollapsingHeader("Connection")) {
            Buffers & b = buffers()[s];
            text(s->robotIp, b.ip, "Robot IP", "IP address of the robot controller (applied with Enter)");
            text(s->scriptFile, b.script, "Script", "URScript sent to the External Control program (applied with Enter)");
        }
    }

private:
    static constexpr ImVec4 GREEN{0.30f, 0.80f, 0.35f, 1.0f};
    static constexpr ImVec4 BLUE{0.35f, 0.65f, 1.00f, 1.0f};
    static constexpr ImVec4 ORANGE{1.00f, 0.62f, 0.15f, 1.0f};
    static constexpr ImVec4 RED{0.95f, 0.30f, 0.25f, 1.0f};
    static constexpr ImVec4 GREY{0.60f, 0.60f, 0.60f, 1.0f};
    static constexpr double RAD_TO_DEG = 180.0 / M_PI;

    // text being edited, for each robot
    struct Buffers { std::vector<char> ip, script; };
    static std::unordered_map<const UrMotionShared *, Buffers> & buffers() {
        static std::unordered_map<const UrMotionShared *, Buffers> b;
        return b;
    }

    template<class T>
    static void set(core::Params<T> * p, const T & v) {
        p->setValue(v);
        visual::notify_user_data_edit(p);
    }

    template<class T>
    static void set(Setting<T> * p, const T & v) { p->setValue(v); }

    static void badge(const char * label, const ImVec4 & color) {
        ImGui::PushStyleColor(ImGuiCol_Button, color);
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, color);
        ImGui::PushStyleColor(ImGuiCol_ButtonActive, color);
        ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0, 0, 0, 1));
        ImGui::SmallButton(label);
        ImGui::PopStyleColor(4);
    }

    static void colored(const ImVec4 & c) {
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(c.x * 0.7f, c.y * 0.7f, c.z * 0.7f, 1.0f));
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, c);
        ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4(c.x * 0.5f, c.y * 0.5f, c.z * 0.5f, 1.0f));
    }

    // slider on a setting, with the value in a second unit (factor > 0) displayed next to it
    static void slider(const char * label, Setting<double> * p, double min, double max, const char * format,
                       double factor, const char * unit, const char * help) {
        double v = p->getValue();
        ImGui::SetNextItemWidth(220);
        if (ImGui::SliderScalar(label, ImGuiDataType_Double, &v, &min, &max, format, ImGuiSliderFlags_AlwaysClamp))
            set(p, v);
        ImGui::SetItemTooltip("%s (Ctrl+click to type a value)", help);
        if (factor > 0.0) {
            ImGui::SameLine();
            ImGui::TextColored(GREY, "%.1f %s", v * factor, unit);
        }
    }

    static void text(Setting<std::string> * p, std::vector<char> & buffer, const char * label, const char * help) {
        if (buffer.empty() || !ImGui::IsAnyItemActive()) {
            buffer.assign(p->getValue().begin(), p->getValue().end());
            buffer.resize(p->getValue().size() + 256, '\0');
        }
        ImGui::SetNextItemWidth(300);
        if (ImGui::InputText(label, buffer.data(), buffer.size(), ImGuiInputTextFlags_EnterReturnsTrue))
            set(p, std::string(buffer.data()));
        ImGui::SetItemTooltip("%s", help);
    }

    static bool drawPose(core::DataLinkIn<Rigid> * link) {
        if (!link->isConnected()) {
            ImGui::TextColored(RED, "target is not connected");
            return false;
        }
        const Rigid & pose = link->getValue();
        const auto & c = pose.getCenter();
        const auto r = pose.getOrientation().quatToRotationVector();
        const double angle = std::sqrt(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]);
        if (ImGui::BeginTable("pose", 3, ImGuiTableFlags_Borders | ImGuiTableFlags_SizingStretchSame)) {
            ImGui::TableSetupColumn("x");
            ImGui::TableSetupColumn("y");
            ImGui::TableSetupColumn("z");
            ImGui::TableHeadersRow();
            ImGui::TableNextRow();
            for (unsigned i = 0; i < 3; i++) {
                ImGui::TableSetColumnIndex(i);
                ImGui::Text("%.2f", c[i]);
            }
            ImGui::EndTable();
        }
        ImGui::Text("Rotation: %.1f deg around (%.3f, %.3f, %.3f)", angle * RAD_TO_DEG,
                    angle > 1e-9 ? r[0] / angle : 0.0, angle > 1e-9 ? r[1] / angle : 0.0, angle > 1e-9 ? r[2] / angle : 1.0);
        ImGui::TextColored(GREY, "target, in the world of Assist (frame of end_effector, cm)");
        return true;
    }
};

} // namespace assist::robot::ur
