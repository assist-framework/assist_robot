#pragma once

#include <assist/core/model/Base.h>
#include <assist/core/model/TaskNode.h>
#include <assist/core/type/RigidTypes.h>
#include <assist/core/Context.h>
#include <assist/robot/RobotModel.h>
#include <assist/robot/meshes/RobotMesh.h>

namespace assist::robot::meshes {

class RobotDrawer : virtual public core::TaskNode {
public:

    core::DataLinkIn<RobotModel> d_model;
    core::DataLinkIn<RobotJoints> d_joints;
    core::DataLinkIn<RobotMeshCollection> d_meshes;
    core::DataLinkIn<RobotTransform> d_transform;

    RobotDrawer()
    : d_model(initLink(&d_model,"model","Input pose of robot"))
    , d_joints(initLink(&d_joints,"joints","input Joints"))
    , d_meshes(initLink(&d_meshes,"meshes","Input pose of robot"))
    , d_transform(initLink(&d_transform,"transform","Input pose of robot")){
        installTask("install", std::bind(&RobotDrawer::install,this,std::placeholders::_1))
        .addRequirements(core::TaskRequirement_Connected::create({&d_model,&d_joints,&d_meshes}))
        .addRequirements(core::TaskRequirement_DataValid::create({&d_meshes}))
//        .addInputs(core::TaskInput_OnModification::create({&d_joints}))
        .addInputs(core::TaskInput_OnTaskValidation::create())
        ;

        installTask("uninstall", std::bind(&RobotDrawer::uninstall,this,std::placeholders::_1))
        .addInputs(core::TaskInput_OnDisconnection::create({&d_model,&d_joints,&d_meshes}))
        .addInputs(core::TaskInput_OnDataInValidation::create({&d_meshes}))
        ;


        installTask("update_position", std::bind(&RobotDrawer::update_positions,this,std::placeholders::_1))
        .addRequirements(core::TaskRequirement_Connected::create({&d_model,&d_joints,&d_meshes}))
        .addRequirements(core::TaskRequirement_DataValid::create({&d_meshes}))
        .addInputs(core::TaskInput_OnTaskValidation::create())
        .addCondition(core::TaskCondition_Lambda::create([this](){ return d_joints.getValue().size()+1 == d_model.getValue().size(); }))
        .addInputs(core::TaskInput_OnModification::create({&d_joints}))
        ;
    }

    unsigned mesh_size() {
        if (d_meshes.isValid()) return d_meshes.getValue().size();
        return 0;
    }

    void register_data() {
        if (d_meshes.getValue().size() != d_model.getValue().size()) {
            std::cerr << "INCONSISTENT MODEL SIZE : mesh=" << d_meshes.getValue().size() << " and model=" << d_model.getValue().size() << std::endl;
            return;
        }

//        uninstall(NULL);
        for (unsigned i=m_out_position.size();i<d_meshes.getValue().size();i++) {
            std::string name = std::string("pos") + std::to_string(i);
            DataOut<std::vector<Vec3d> > * data = new DataOut<std::vector<Vec3d> >(initData(data,name.c_str(),"list of Position"));
            m_out_position.push_back(data);
            registerOutputData(m_out_position[i]);
        }

        for (unsigned i=m_out_triangles.size();i<d_meshes.getValue().size();i++) {
            std::string name = std::string("tri") + std::to_string(i);
            DataOut<std::vector<Vec3u> > * data = new DataOut<std::vector<Vec3u> >(initData(data,name.c_str(),"list of Triangles"));
            m_out_triangles.push_back(data);
            registerOutputData(m_out_triangles[i]);
        }
    }

    void install(core::TaskEvent * ) {
        std::cout << "INSTALL " << std::endl;

        register_data();

        m_initPositions.clear();
        m_initPositions.resize(d_meshes.getValue().size());
        for (unsigned i=0;i<d_meshes.getValue().size();i++) {
            {
                std::vector<Vec3d> & vec_pos_data = m_initPositions[i];
                const double * pos = d_meshes.getValue().getPositions(i);
                const unsigned npos = d_meshes.getValue().getNbPositions(i);
                vec_pos_data.resize(npos/3);

                for (unsigned j=0;j<vec_pos_data.size();j++) {
                    vec_pos_data[j] = Vec3d(pos[j*3+0],pos[j*3+1],pos[j*3+2]);
                }
            }

            {
                std::vector<Vec3u> & vec_tri_data = m_out_triangles[i]->beginEdit();
                const unsigned * tri = d_meshes.getValue().getTriangles(i);
                const unsigned ntri = d_meshes.getValue().getNbTriangles(i);
                for (unsigned j=0;j<ntri/3;j++) {
                    vec_tri_data.push_back(Vec3u(tri[j*3+0],tri[j*3+1],tri[j*3+2]));
                }
                m_out_triangles[i]->endEdit();
            }
        }

        update_positions(NULL);
    }

    void uninstall(core::TaskEvent * ) {
        std::cout << "UNINSTALL " << std::endl;

        for (unsigned i=0;i<m_out_position.size();i++) {
            unregisterOutputData(m_out_position[i]);
            delete m_out_position[i];
        }
        m_out_position.clear();

        for (unsigned i=0;i<m_out_triangles.size();i++) {
            unregisterOutputData(m_out_triangles[i]);
            delete m_out_triangles[i];
        }
        m_out_triangles.clear();
    }

    void update_positions(core::TaskEvent * ) {
        RobotTransform t;
        if (d_transform.isConnected()) t=d_transform.getValue();

        for (unsigned i=0;i<m_initPositions.size();i++) {

            const std::vector<Vec3d> & init_pos_data = m_initPositions[i];
            std::vector<Vec3d> & vec_pos_data = m_out_position[i]->beginEdit();

            vec_pos_data.resize(init_pos_data.size());
            for (unsigned j=0;j<init_pos_data.size();j++) {
                vec_pos_data[j] = t.transform_pos(init_pos_data[j]);
            }

            m_out_position[i]->endEdit();

            const Rigid & M1 = d_model.getValue().getLinkTransformation(i,d_joints.getValue()[i]);
            t.appply_transform(M1);
        }
    }

    const std::vector<Vec3d> & getPosition(unsigned i) {
        return m_out_position[i]->getValue();
    }

    const std::vector<Vec3u> & getTriangles(unsigned i) {
        return m_out_triangles[i]->getValue();
    }

private:
    std::vector<std::vector<Vec3d> > m_initPositions;
    std::vector<DataOut<std::vector<Vec3d> > * > m_out_position;
    std::vector<DataOut<std::vector<Vec3u> > * > m_out_triangles;
};


}
