#pragma once

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <assist/gl/visual/VisualModel.h>
#include <assist/robot/RobotDrawer.h>
#include <assist/gl/camera/BaseCamera.h>
#include <assist/core/type/RigidTypes.h>
#include <GL/gl.h>
#include <iostream>
#include <fstream>

#include <assist/robot/data/IIWARobot.h>
#include <assist/robot/robots/iiwa.h>

namespace assist::robot {

template<class ROBOT,class MODEL_MESH>
class RobotViewer : public gl::VisualModel<RobotDrawer<ROBOT> > {
public:
    typedef typename ROBOT::MODEL MODEL;

    typedef core::Vec<MODEL::size(),double> Joint;
    typedef core::Vec<6,bool> TargetDof;
    typedef core::Vec<MODEL::size(),bool> JointDof;

    RobotViewer() {}

    void internalBBox(gl::BoundingBox & res, unsigned meshId, const Rigid & M1) {
        const double * X = MODEL_MESH::getMeshPositions(meshId);
        unsigned szX = MODEL_MESH::getMeshPositionSize(meshId);

        for (unsigned j=0;j<szX;j+=3) {
            Vector3 pos(X[j],X[j+1],X[j+2]);
            Vector3 pos_in_space = M1.getOrientation().rotate(pos) + M1.getCenter();
            res.include(Vector3(pos_in_space[0],pos_in_space[1],pos_in_space[2]));
        }
    }
    virtual void computeBBox(RobotDrawer<ROBOT> * object, gl::BoundingBox & bbox)
    {
        Rigid T;

        internalBBox(bbox,0,T);
        for (unsigned i=0;i<MODEL::size();i++) {
            Rigid M1 = object->getData().directModel(object->getData().getJoints());

            T.getCenter() = T.getCenter() + T.getOrientation().rotate(M1.getCenter());
            T.getOrientation() = T.getOrientation() * M1.getOrientation();

            internalBBox(bbox,i+1,T);
        }
    }


    virtual void draw(RobotDrawer<ROBOT> * object,gl::BaseCamera * /*c*/) override {
        glMatrixMode(GL_MODELVIEW);
        glPushMatrix();

//          glDisable(GL_LIGHTING);
        glEnable(GL_LIGHTING);
        glEnable(GL_CULL_FACE);
        glLightModeli(GL_LIGHT_MODEL_TWO_SIDE, GL_TRUE);
        glBlendFunc(GL_ZERO, GL_ONE_MINUS_SRC_ALPHA);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE);
        glDepthMask(GL_TRUE);


//        glDisable(GL_LIGHTING);
//        glDisable(GL_CULL_FACE);

        glColor3f(1.0,1.0,1.0);

        draw_mesh(0);
        for (unsigned i=0;i<MODEL::size();i++) {
            Rigid M1 = object->getData().getLinkTransformation(i,object->getData().getJoints()[i]);

            double N[4][4];
            M1.writeOpenGlMatrix((double*)N);
            glMultMatrixd((double*)N);
            draw_mesh(i+1);
        }

        glPopMatrix();
//        glDisable(GL_LIGHTING);
    }

    void draw_mesh(unsigned meshId) {
        const double * position = MODEL_MESH::getMeshPositions(meshId);
        unsigned ntriangles = MODEL_MESH::getMeshTriangleSize(meshId);
        const unsigned * triangles = MODEL_MESH::getMeshTriangles(meshId);

        glVertexPointer(3, GL_DOUBLE, 0, position);
        glDrawElements(GL_TRIANGLES, ntriangles, GL_UNSIGNED_INT, triangles);
    }



    virtual void computeBBox(assist::gl::BoundingBox & bbox) override { computeBBox(this->getThis(),bbox); };

    virtual void draw(gl::BaseCamera * c) override { draw(this->getThis(),c); };



};

template<>
void RobotViewer<IIWARobot,IIWAMeshes>::computeBBox(assist::gl::BoundingBox & bbox)
{
//    static bool done = false;
//    std::vector<Rigid> m_VisualRegistration = {
//            Rigid(Vec3d(0.0, 0.0, 0.0), Quat(0, 0, 0, 1)), Rigid(Vec3d(0.0, 0.0, -0.204), Quat(0, 0, 0, 1)),
//            Rigid(Vec3d(0.0, 0.0, 0.0), Quat(0, 0, 1, 0)), Rigid(Vec3d(0.0, 0.0, -0.215), Quat(0, 0, 0, 1)),
//            Rigid(Vec3d(0.0, 0.0, 0.0), Quat(0, 0, 0, 1)), Rigid(Vec3d(0.0, 0.0, -0.22), Quat(0, 0, 0, 1)),
//            Rigid(Vec3d(0.0, 0.0, 0.0), Quat(1, 0, 0, 0)), Rigid(Vec3d(0.0, 0.0, -0.25), Quat(0, 0, 0, 1))};
//
//    if(!done)
//    {
//        for(unsigned meshId = 0; meshId<m_VisualRegistration.size(); ++meshId)
//        {
//            std::ofstream file("positions" + std::to_string(meshId) + ".txt");
//
//
//
//            const double * position = IIWAMeshes::getMeshPositions(meshId);
//            unsigned nbPoints = IIWAMeshes::getMeshPositionSize(meshId);
//
//            std::cout<<"nbPoints : "<<nbPoints<<std::endl;
//            Vec4d pos;
//            for(unsigned i=0; i<(nbPoints/3); ++i)
//            {
//                memcpy(pos.data(),position+i*3,3*sizeof(double));
//                pos[3] = 1;
//                pos = m_VisualRegistration[meshId].transform()*pos;
//                file << pos[0] <<", " << pos[1] <<", " << pos[2];
//                if(i != ((nbPoints/3)-1))
//                    file << ", ";
//            }
//        }
//        done = true;
//    }
    std::cout<<"IIWA COMPUTE BBOX"<<std::endl;
    computeBBox(this->getThis(),bbox);
};

}
