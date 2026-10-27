#pragma once

#include <assist/robot/ur/UrMovePanel.h>
#include <assist/visual/widget/WidgetData.h>

#include <cmath>
#include <string>
#include <vector>

namespace assist::robot::ur {

/*!
* \brief Settings and command panel of a UrMove block: state, mode, speeds, targets, go and stop
*/
class UrMovePanelWidget : public visual::TBaseWidgetData<UrMovePanel> {
public:

    UrMovePanelWidget(core::Base * d)
    : TBaseWidgetData<UrMovePanel>(d) {}

    unsigned getMinimumHeight() override { return 520; }

    void draw(float /*width*/, float /*height*/) override {
        const UrMovePanel * panel = getValue();
        UrMoveShared * s = panel ? panel->shared() : nullptr;
        if (!s) {
            ImGui::TextColored(GREY, "Not connected to a UrMove block");
            return;
        }

        const bool active = s->active->getValue();
        const bool ready = s->ready->getValue();
        const bool moving = s->moving->getValue();
        const bool following = s->following->getValue();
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
        ImGui::SetItemTooltip("The robot follows targetJoints in real time (500 Hz) until Stop");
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
            slider("Acceleration##l", s->toolAcceleration, 10.0, 1000.0, "%.0f mm/s2", 0.0, "", "Acceleration of the tool");
        } else {
            slider("Max speed##c", s->streamSpeed, 0.01, s->maxJointSpeed, "%.2f rad/s", RAD_TO_DEG, "deg/s",
                   "Maximum speed of each joint: a jump of the target becomes a smooth motion at most at this speed");
            slider("Max acceleration##c", s->streamAcceleration, 0.1, s->maxStreamAcceleration, "%.2f rad/s2", RAD_TO_DEG, "deg/s2",
                   "Maximum acceleration of each joint (the command brakes before the target)");
            slider("Start tolerance##c", s->startTolerance, 0.0, s->maxStartTolerance, "%.3f rad", RAD_TO_DEG, "deg",
                   "Following refused if the target is further from the robot (do a point to point motion first)");
        }

        // ---------------- target
        ImGui::SeparatorText("Target");
        bool targetOk;
        if (!continuous && linear) targetOk = drawPose(s->targetPose);
        else targetOk = drawJoints(s->targetJoints);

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
        ImGui::SetItemTooltip("%s", canGo ? (continuous ? "Starts the following of targetJoints" : "Sends one motion to the target") : why);

        ImGui::SameLine();
        ImGui::BeginDisabled(!(moving || following));
        colored(RED);
        if (ImGui::Button("STOP", ImVec2(120, buttonHeight)) && (moving || following)) s->stop();
        ImGui::PopStyleColor(3);
        ImGui::EndDisabled();
        ImGui::SetItemTooltip("Cancels the motion or stops the following (the robot program keeps running)");

        if (!continuous) {
            const bool succeeded = s->lastSucceeded->getValue();
            ImGui::TextColored(succeeded ? GREEN : GREY, "Last motion: %s", succeeded ? "target reached" : "none or not completed");
        }

        // ---------------- connection
        if (ImGui::CollapsingHeader("Connection")) {
            text(s->robotIp, m_ip, "Robot IP", "IP address of the robot controller (applied with Enter)");
            text(s->scriptFile, m_script, "Script", "URScript sent to the External Control program (applied with Enter)");
        }
    }

private:
    static constexpr ImVec4 GREEN{0.30f, 0.80f, 0.35f, 1.0f};
    static constexpr ImVec4 BLUE{0.35f, 0.65f, 1.00f, 1.0f};
    static constexpr ImVec4 ORANGE{1.00f, 0.62f, 0.15f, 1.0f};
    static constexpr ImVec4 RED{0.95f, 0.30f, 0.25f, 1.0f};
    static constexpr ImVec4 GREY{0.60f, 0.60f, 0.60f, 1.0f};
    static constexpr double RAD_TO_DEG = 180.0 / M_PI;

    std::vector<char> m_ip, m_script;

    template<class T>
    static void set(core::Params<T> * p, const T & v) {
        p->setValue(v);
        visual::notify_user_data_edit(p);
    }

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

    // slider on a parameter, with the value in a second unit (factor > 0) displayed next to it
    static void slider(const char * label, core::Params<double> * p, double min, double max, const char * format,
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

    void text(core::Params<std::string> * p, std::vector<char> & buffer, const char * label, const char * help) {
        if (buffer.empty() || !ImGui::IsAnyItemActive()) {
            buffer.assign(p->getValue().begin(), p->getValue().end());
            buffer.resize(p->getValue().size() + 256, '\0');
        }
        ImGui::SetNextItemWidth(300);
        if (ImGui::InputText(label, buffer.data(), buffer.size(), ImGuiInputTextFlags_EnterReturnsTrue))
            set(p, std::string(buffer.data()));
        ImGui::SetItemTooltip("%s", help);
    }

    static bool drawJoints(core::DataLinkIn<RobotJoints> * link) {
        static const char * names[6] = {"Base", "Shoulder", "Elbow", "Wrist 1", "Wrist 2", "Wrist 3"};
        if (!link->isConnected()) {
            ImGui::TextColored(RED, "targetJoints is not connected");
            return false;
        }
        const RobotJoints & q = link->getValue();
        if (q.size() != 6) {
            ImGui::TextColored(RED, "targetJoints must contain 6 joints (%d)", (int) q.size());
            return false;
        }
        if (ImGui::BeginTable("joints", 6, ImGuiTableFlags_Borders | ImGuiTableFlags_SizingStretchSame)) {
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
        ImGui::TextColored(GREY, "targetJoints (rad), shown in degrees");
        return true;
    }

    static bool drawPose(core::DataLinkIn<Rigid> * link) {
        if (!link->isConnected()) {
            ImGui::TextColored(RED, "targetPose is not connected");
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
                ImGui::Text("%.1f mm", c[i]);
            }
            ImGui::EndTable();
        }
        ImGui::Text("Rotation: %.1f deg around (%.3f, %.3f, %.3f)", angle * RAD_TO_DEG,
                    angle > 1e-9 ? r[0] / angle : 0.0, angle > 1e-9 ? r[1] / angle : 0.0, angle > 1e-9 ? r[2] / angle : 1.0);
        ImGui::TextColored(GREY, "targetPose (mm), base frame of the robot");
        return true;
    }
};

} // namespace assist::robot::ur
