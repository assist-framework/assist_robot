#pragma once

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <assist/robot/RobotModel.h>
#include <assist/core/type/RigidTypes.h>
#include <assist/visual/widget/WidgetData.h>

#include <iostream>
#include <fstream>

namespace assist::robot {

class RobotTransformWidget : public visual::TBaseWidgetData<RobotTransform> {
public:

    RobotTransformWidget(core::ConnectableData<RobotTransform> * d)
    : TBaseWidgetData<RobotTransform>(d) {}

    void draw(float /*w*/, float /*h*/) {
        const RobotTransform * d = this->getValue();
        if (!d) return;

        const RobotTransform & data = *d;

        Vec3f t(data[0][3],data[1][3],data[2][3]);
        Mat3x3d mat;
        for (unsigned i=0;i<3;i++) {
            for (unsigned j=0;j<3;j++) {
                mat[i][j] = data[i][j];
            }
        }
        Quat q;
        q.fromMatrix(mat);
        Vec3f euler = q.toEulerVector();
        euler[0] *= 180.0 / M_PI;
        euler[1] *= 180.0 / M_PI;
        euler[2] *= 180.0 / M_PI;
        float scale = data[3][3];

        if (ImGui::InputFloat("x", &t[0])) {
            update_translation(t);
        }
        if (ImGui::InputFloat("y", &t[1])) {
            update_translation(t);
        }
        if (ImGui::InputFloat("z", &t[2])) {
            update_translation(t);
        }
        if (ImGui::SliderFloat("Rx", &euler[0], -180,180)) {
            update_rotation(euler);
        }
        if (ImGui::SliderFloat("Ry", &euler[1], -180,180)) {
            update_rotation(euler);
        }
        if (ImGui::SliderFloat("Rz", &euler[2], -180,180)) {
            update_rotation(euler);
        }
        if (ImGui::InputFloat("scale", &scale)) {
            update_scale(scale);
        }
    }

    void update_scale(double scale) {
        if (auto data = this->beginEdit()) {
            (*data)[3][3] = scale;
            endEdit();
        }
    }


    void update_translation(Vec3f tr) {
        if (auto data = this->beginEdit()) {
            (*data)[0][3] = tr[0];
            (*data)[1][3] = tr[1];
            (*data)[2][3] = tr[2];
            endEdit();
        }
    }

    void update_rotation(Vec3f euler) {
        if (auto data = this->beginEdit()) {
            auto q = Quatd::fromEuler(euler[0]*M_PI/180.0,
                                      euler[1]*M_PI/180.0,
                                      euler[2]*M_PI/180.0);
            Mat3x3d mat;
            q.toMatrix(mat);
            for (unsigned i=0;i<3;i++) {
                for (unsigned j=0;j<3;j++) {
                    (*data)[i][j] = mat[i][j];
                }
            }
            this->endEdit();
        }
    }
};



class RobotJointsWidget : public visual::TBaseWidgetData<RobotJoints> {
public:

    RobotJointsWidget(core::ConnectableData<RobotJoints> * d)
    : TBaseWidgetData<RobotJoints>(d) {}

    void draw(float /*w*/, float /*h*/) {
        const RobotJoints * d = getValue();
        if (!d) return;

        const RobotJoints & data = *d;

        int size = data.size();
        if (ImGui::InputInt("size", &size)) {
            if (RobotJoints * joints = this->beginEdit()) {
                joints->resize(size);
                this->endEdit();
            }
        }

        m_name.resize(data.size());

        for (unsigned i=0;i<data.size();i++) {
            float v = data[i];
            m_name[i] = std::string("Joint") + std::to_string(i);
            if (ImGui::SliderFloat(m_name[i].c_str(), &v, -M_PI,M_PI)) {
                if (auto joints = this->beginEdit()) {
                    (*joints)[i] = v;
                    this->endEdit();
                }
            }
        }
    }

protected:
    std::vector<std::string> m_name;
};

}
