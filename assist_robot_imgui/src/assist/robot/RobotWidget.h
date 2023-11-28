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

class RobotTransformWidget : public visual::WidgetData {
public:

    typedef core::BaseTDataContainer<RobotTransform> DATA;

    RobotTransformWidget(typename DATA::WPtr p)
    : m_data(p){}

    void draw(float /*w*/, float /*h*/) {
        auto d = m_data.lock();
        if (!d) return;

        const RobotTransform & data = d->getValue();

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
            update_translation(d,t);
        }
        if (ImGui::InputFloat("y", &t[1])) {
            update_translation(d,t);
        }
        if (ImGui::InputFloat("z", &t[2])) {
            update_translation(d,t);
        }
        if (ImGui::SliderFloat("Rx", &euler[0], -180,180)) {
            update_rotation(d,euler);
        }
        if (ImGui::SliderFloat("Ry", &euler[1], -180,180)) {
            update_rotation(d,euler);
        }
        if (ImGui::SliderFloat("Rz", &euler[2], -180,180)) {
            update_rotation(d,euler);
        }
        if (ImGui::InputFloat("scale", &scale)) {
            update_scale(d,scale);
        }
    }

    void update_scale(std::shared_ptr<DATA> & d, double scale) {
        RobotTransform & data = d->beginEdit();
        data[3][3] = scale;
        d->endEdit();
    }


    void update_translation(std::shared_ptr<DATA> & d, Vec3f tr) {
        RobotTransform & data = d->beginEdit();
        data[0][3] = tr[0];
        data[1][3] = tr[1];
        data[2][3] = tr[2];
        d->endEdit();
    }

    void update_rotation(std::shared_ptr<DATA> & d, Vec3f euler) {
        auto q = Quatd::fromEuler(euler[0]*M_PI/180.0,
                                  euler[1]*M_PI/180.0,
                                  euler[2]*M_PI/180.0);
        Mat3x3d mat;
        q.toMatrix(mat);
        RobotTransform & data = d->beginEdit();
        for (unsigned i=0;i<3;i++) {
            for (unsigned j=0;j<3;j++) {
                data[i][j] = mat[i][j];
            }
        }
        d->endEdit();
    }


protected:
    typename DATA::WPtr m_data;
};



class RobotJointsWidget : public visual::WidgetData {
public:

    typedef core::BaseTDataContainer<RobotJoints> DATA;

    RobotJointsWidget(typename DATA::WPtr p)
    : m_data(p){}

    void draw(float /*w*/, float /*h*/) {
        auto d = m_data.lock();
        if (!d) return;

        const RobotJoints & data = d->getValue();

        int size = data.size();
        if (ImGui::InputInt("size", &size)) {
            RobotJoints & joints = d->beginEdit();
            joints.resize(size);
            d->endEdit();
        }

        m_name.resize(data.size());

        for (unsigned i=0;i<data.size();i++) {
            float v = data[i];
            m_name[i] = std::string("Joint") + std::to_string(i);
            if (ImGui::SliderFloat(m_name[i].c_str(), &v, -M_PI,M_PI)) {
                RobotJoints & joints = d->beginEdit();
                joints[i] = v;
                d->endEdit();
            }
        }
    }

protected:
    typename DATA::WPtr m_data;
    std::vector<std::string> m_name;
};

}
