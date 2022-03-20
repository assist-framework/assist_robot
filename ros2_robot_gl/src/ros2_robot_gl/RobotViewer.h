#pragma once

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <sofa/core/visual/VisualModel.h>
#include <sofa/type/RigidTypes.h>
#include <GL/gl.h>
#include <sofa/core/objectmodel/DataCallback.h>

namespace ros2::robot {

template<class ROBOT,class MODEL_MESH>
class RobotViewer : public sofa::core::visual::TVisualModel<ROBOT> {
public:
    typedef typename ROBOT::MODEL MODEL;

    typedef sofa::type::Vec<MODEL::size(),double> Joint;
    typedef sofa::type::Vec<6,bool> TargetDof;
    typedef sofa::type::Vec<MODEL::size(),bool> JointDof;

    typedef sofa::type::Vector3 Vector3;
    typedef sofa::type::Rigid3dTypes Rigid;
    typedef sofa::type::Quatd Quat;
    typedef sofa::type::Mat3x3d Matrix3d;

    RobotViewer(ROBOT * robot)
    : sofa::core::visual::TVisualModel<ROBOT>(robot) {}

    void internalBBox(sofa::type::BoundingBox & res, unsigned meshId, const Rigid & M1) {
        const double * X = MODEL_MESH::getMeshPositions(meshId);
        unsigned szX = MODEL_MESH::getMeshPositionSize(meshId);

        for (unsigned j=0;j<szX;j+=3) {
            Vector3 pos(X[j],X[j+1],X[j+2]);
            Vector3 pos_in_space = M1.getOrientation().rotate(pos) + M1.getCenter();
            res.include(sofa::type::Vector3(pos_in_space[0],pos_in_space[1],pos_in_space[2]));
        }
    }

    virtual void computeBBox(ROBOT * robot, sofa::type::BoundingBox & bbox) override {
        Rigid T;

        internalBBox(bbox,0,T);
        for (unsigned i=0;i<MODEL::size();i++) {
            Rigid M1 = robot->directModel(robot->getJoints());

            T.getCenter() = T.getCenter() + T.getOrientation().rotate(M1.getCenter());
            T.getOrientation() = T.getOrientation() * M1.getOrientation();

            internalBBox(bbox,i+1,T);
        }
    }

    void draw_mesh(unsigned meshId) {
        const double * position = MODEL_MESH::getMeshPositions(meshId);
        unsigned ntriangles = MODEL_MESH::getMeshTriangleSize(meshId);
        const unsigned * triangles = MODEL_MESH::getMeshTriangles(meshId);

        glVertexPointer(3, GL_DOUBLE, 0, position);
        glDrawElements(GL_TRIANGLES, ntriangles, GL_UNSIGNED_INT, triangles);
    }

    virtual void draw(ROBOT * robot, const sofa::core::visual::VisualParams * /*flag*/) override {
        glMatrixMode(GL_MODELVIEW);
        glPushMatrix();

//          glDisable(GL_LIGHTING);
        glEnable(GL_LIGHTING);
//        glEnable(GL_CULL_FACE);
//        glDisable(GL_LIGHTING);
//        glDisable(GL_CULL_FACE);

        glColor3f(1.0,1.0,1.0);

        draw_mesh(0);
        for (unsigned i=0;i<MODEL::size();i++) {
            Rigid M1 = robot->getLinkTransformation(i,robot->getJoints()[i]);

            double N[4][4];
            M1.writeOpenGlMatrix((double*)N);
            glMultMatrixd((double*)N);
            draw_mesh(i+1);
        }

        glPopMatrix();
//        glDisable(GL_LIGHTING);
    }


};

}
