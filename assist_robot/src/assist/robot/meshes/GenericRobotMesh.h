#pragma once

#include <assist/core/model/Base.h>
#include <assist/core/model/TaskNode.h>
#include <assist/robot/ToolBox.h>
#include <assist/core/model/TaskPolicy.h>
#include <assist/robot/meshes/RobotMesh.h>
#include <assist/robot/RobotModel.h>

namespace assist::robot::meshes {

class RobotMesh {
public:

    virtual unsigned index() const = 0;

    virtual unsigned getNbPositions() const = 0;

    virtual const double * getPositions() const = 0;

    virtual unsigned getNbTriangles() const = 0;

    virtual const unsigned * getTriangles() const = 0;

    friend inline std::istream& operator >> ( std::istream& in, RobotMesh & )
    { return in; }

    friend inline std::ostream& operator << (std::ostream& out, const RobotMesh & )
    { return out; }
};

class GenericRobotMesh : public core::TaskNode {
public:

    class RobotListMeshCollection : public RobotMeshCollection {
    public:
        RobotListMeshCollection(GenericRobotMesh* l)
        : m_container(l) {}

        unsigned size() const  override {
            return m_container->d_meshes.size();
        }

        unsigned getNbPositions(unsigned id) const  override {
            for (unsigned i=0;i<m_container->d_meshes.size();i++) {
                if (m_container->d_meshes.getValue(i).index() == id) {
                    return m_container->d_meshes.getValue(i).getNbPositions();
                }
            }
            return 0;
        }

        const double * positions(unsigned id) const  override {
            for (unsigned i=0;i<m_container->d_meshes.size();i++) {
                if (m_container->d_meshes.getValue(i).index() == id) {
                    return m_container->d_meshes.getValue(i).getPositions();
                }
            }
            return NULL;
        }

        unsigned getNbTriangles(unsigned id) const  override {
            for (unsigned i=0;i<m_container->d_meshes.size();i++) {
                if (m_container->d_meshes.getValue(i).index() == id) {
                    return m_container->d_meshes.getValue(i).getNbTriangles();
                }
            }
            return 0;
        }

        const unsigned * triangles(unsigned id) const override {
            for (unsigned i=0;i<m_container->d_meshes.size();i++) {
                if (m_container->d_meshes.getValue(i).index() == id) {
                    return m_container->d_meshes.getValue(i).getTriangles();
                }
            }
            return 0;
        }

    private:
        GenericRobotMesh * m_container;
    };

    core::DataLinkIn<RobotModel> d_model;
    core::DataListInput<RobotMesh> d_meshes;
    core::DataOut<RobotListMeshCollection> d_collection;

    GenericRobotMesh()
    : d_model(initLink(&d_model,"model", "2D image output"))
    , d_meshes(initLink(&d_meshes,"meshes", "2D image output"))
    , d_collection(initData(&d_collection, RobotListMeshCollection(this), "collection", "2D image output")) {
        d_collection.invalidate();

        installTask("validation", std::bind(&GenericRobotMesh::validation,this,std::placeholders::_1))
        .addRequirements(core::TaskRequirement_Connected::create({&d_model,&d_collection}))
        .addInputs(core::TaskInput_OnConnection::create({&d_meshes}))
        .addInputs(core::TaskInput_OnDisconnection::create({&d_meshes}))
        .addInputs(core::TaskInput_OnModification::create({&d_meshes}))
        .addInputs(core::TaskInput_OnTaskValidation::create())
        ;
    }

    void validation(core::TaskEvent * ) {
        std::vector<bool> valid(d_model.getValue().size()+1,false);
        for (unsigned i=0;i<d_meshes.size();i++) {
            valid[d_meshes.getValue(i).index()] = true;
        }

        std::cout << "Valid = " << valid << std::endl;

        for (unsigned i=0;i<valid.size();i++) {
            if (!valid[i]) {
                d_collection.invalidate();
                return;
            }
        }

        d_collection.validate();
    }
};


class TmpRobotMesh : public core::TaskNode {
public:

    class TmpRobotMeshData : public RobotMesh {
    public:
        TmpRobotMeshData(TmpRobotMesh * r)
        : m_robot(r) {}

        unsigned index() const override {
            return m_robot->p_id.getValue();
        }

        unsigned getNbPositions() const override {
            return 0;
        }

        const double * getPositions() const override {
            return NULL;
        }

        unsigned getNbTriangles() const override {
            return 0;
        }

        const unsigned * getTriangles() const override {
            return NULL;
        }
    private:
        TmpRobotMesh * m_robot;
    };

    Params<unsigned> p_id;
    DataOut<TmpRobotMeshData> p_robot;

    TmpRobotMesh()
    : p_id(initParams(&p_id,"jointid", "2D image output"))
    , p_robot(initData(&p_robot, TmpRobotMeshData(this), "robot", "2D image output"))
    {
        installTask("changeId", std::bind(&TmpRobotMesh::idChange,this,std::placeholders::_1))
        .addInputs(core::TaskInput_OnModification::create({&p_id}))
        ;
    }


    void idChange(core::TaskEvent * ) {
        p_robot.beginEdit();
        p_robot.endEdit();
    }
};

}
