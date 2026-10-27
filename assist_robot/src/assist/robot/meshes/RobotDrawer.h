#pragma once

#include <assist/core/model/Base.h>
#include <assist/core/model/nodes/SimpleTaskNode.h>
#include <assist/core/type/RigidTypes.h>
#include <assist/core/model/tasks/TaskRequirements.h>
#include <assist/core/model/Context.h>
#include <assist/robot/RobotModel.h>
#include <assist/robot/meshes/RobotMesh.h>
#include <vector>
#include <iostream>

namespace assist::robot::meshes {

class RobotDrawer : public core::SimpleTaskNode
                  , public core::TaskRequirement_Connected
                  , public core::TaskRequirement_DataValid
                  , public core::TaskInput_OnTaskValidation
                  , public core::TaskInput_OnTaskInvalidation
                  , public core::TaskInput_OnModification {
public:
    core::DataLinkIn<RobotModel> d_model;
    core::DataLinkIn<RobotJoints> d_joints;
    core::DataLinkIn<RobotMeshCollection> d_meshes;
    core::DataLinkIn<RobotTransform> d_transform;

    //-----------------------------------------------------------------
    // Constructor
    //-----------------------------------------------------------------
    RobotDrawer()
        : d_model(_init("model", "Input robot model"))
        , d_joints(_init("joints", "Input joint angles"))
        , d_meshes(_init("meshes", "Input robot meshes"))
        , d_transform(_init("transform", "Transform applied to meshes"))
    {
        addRequirementsConnected({&d_model, &d_joints, &d_meshes});
        addRequirementsDataValid({&d_meshes});

        // Add inputs for modifications
        addInputModification({&d_joints, &d_transform});
    }

    //-----------------------------------------------------------------
    // Task Event Handlers
    //-----------------------------------------------------------------
    void on_validation(core::TaskEvent_TaskValidation *) override {
        if (install()) update_positions();
    }

    void on_invalidation(core::TaskEvent_TaskInvalidation *) override {
        uninstall();
    }

    void on_modification(core::TaskEvent_Modification *) override {
        if (m_out_position.size() == m_initPositions.size()) update_positions();
    }

    //-----------------------------------------------------------------
    // Methods
    //-----------------------------------------------------------------
    // number of meshes actually installed, so that a failed install never exposes missing positions
    unsigned mesh_size() const {
        return m_out_position.size();
    }

private:
    std::vector<std::vector<Vec3d>> m_initPositions;
    std::vector<core::DataOut<std::vector<Vec3d>>*> m_out_position;
    std::vector<core::DataOut<std::vector<Vec3u>>*> m_out_triangles;

    bool register_data() {
        // one mesh for the base, then one mesh per joint
        if (d_meshes.getValue().size() != d_model.getValue().size() + 1) {
            std::cerr << "INCONSISTENT MODEL SIZE : mesh=" << d_meshes.getValue().size()
                      << " and model=" << d_model.getValue().size() << " (expected mesh = model + 1)" << std::endl;
            return false;
        }

        for (unsigned i = m_out_position.size(); i < d_meshes.getValue().size(); i++)
            m_out_position.push_back(new core::DataOut<std::vector<Vec3d>>(_init(std::string("pos" + std::to_string(i)).c_str(), "List of Position")));

        for (unsigned i = m_out_triangles.size(); i < d_meshes.getValue().size(); i++)
            m_out_triangles.push_back(new core::DataOut<std::vector<Vec3u>>(_init(std::string("tri" + std::to_string(i)).c_str(), "List of Triangles")));
        return true;
    }

    bool install() {
        if (!register_data()) return false;
        m_initPositions.clear();
        m_initPositions.resize(d_meshes.getValue().size());

        for (unsigned i = 0; i < d_meshes.getValue().size(); i++) {
            // Positions
            auto& vec_pos_data = m_initPositions[i];
            const double* pos = d_meshes.getValue().getPositions(i);
            const unsigned npos = d_meshes.getValue().getNbPositions(i);
            vec_pos_data.resize(npos / 3);
            for (unsigned j = 0; j < vec_pos_data.size(); j++)
                vec_pos_data[j] = Vec3d(pos[j * 3 + 0], pos[j * 3 + 1], pos[j * 3 + 2]);

            // Triangles
            auto& vec_tri_data = m_out_triangles[i]->beginEdit();
            const unsigned* tri = d_meshes.getValue().getTriangles(i);
            const unsigned ntri = d_meshes.getValue().getNbTriangles(i);
            for (unsigned j = 0; j < ntri / 3; j++)
                vec_tri_data.push_back(Vec3u(tri[j * 3 + 0], tri[j * 3 + 1], tri[j * 3 + 2]));
            m_out_triangles[i]->endEdit();
        }
        return true;
    }

    void uninstall() {
        for (auto* ptr : m_out_position) delete ptr;
        m_out_position.clear();
        for (auto* ptr : m_out_triangles) delete ptr;
        m_out_triangles.clear();
    }

    void update_positions() {
        RobotTransform t;
        if (d_transform.isConnected()) t = d_transform.getValue();

        for (unsigned i = 0; i < m_initPositions.size(); i++) {
            const auto& init_pos_data = m_initPositions[i];
            auto& vec_pos_data = m_out_position[i]->beginEdit();
            vec_pos_data.resize(init_pos_data.size());

            for (unsigned j = 0; j < init_pos_data.size(); j++)
                vec_pos_data[j] = t.transform_pos(init_pos_data[j]);

            m_out_position[i]->endEdit();

            // the last mesh is attached to the last joint, there is no link after it
            if (i >= d_model.getValue().size()) continue;

            double joint = d_joints.isConnected() && d_joints.getValue().size() > i ? d_joints.getValue()[i] : 0;
            const Rigid& M1 = d_model.getValue().getLinkTransformation(i, joint);
            t.apply_transform(M1);
        }
    }

public:
    const std::vector<Vec3d>& getPosition(unsigned i) const { return m_out_position[i]->getValue(); }
    const std::vector<Vec3u>& getTriangles(unsigned i) const { return m_out_triangles[i]->getValue(); }
};

} // namespace assist::robot::meshes
