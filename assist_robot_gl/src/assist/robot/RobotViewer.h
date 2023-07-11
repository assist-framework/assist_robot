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
        if(!object->isDataAvail()) return;
        internalBBox(bbox,0,T);
        for (unsigned i=0;i<MODEL::size();i++) {
            Rigid M1 = object->getData().directModel(object->getData().getJoints());

            T.getCenter() = T.getCenter() + T.getOrientation().rotate(M1.getCenter());
            T.getOrientation() = T.getOrientation() * M1.getOrientation();

            internalBBox(bbox,i+1,T);
        }
    }


    virtual void draw(RobotDrawer<ROBOT> * object,gl::BaseCamera * /*c*/) override {

        if(!object->isDataAvail()) return;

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
        double scale = 0.03;

        assist::gl::DrawTool::setMaterial(Vec4f(0.6,0.6,0.6,0.9));

        Rigid Base = object->getData().getBasePosition();
        double N[4][4];
        Base.writeOpenGlMatrix((double*)N);
        glMultMatrixd((double*)N);
        draw_mesh(0);
        assist::gl::DrawTool::resetMaterial();

        for (unsigned i=0;i<MODEL::size();i++) {
            Rigid M1 = object->getData().getLinkTransformation(i,object->getData().getJoints()[i]);

            //TODO apply robot scale on textures !
            double N[4][4];
            M1.writeOpenGlMatrix((double*)N);
            glMultMatrixd((double*)N);
            assist::gl::DrawTool::setMaterial(Vec4f(0.6,0.6,0.6,0.9));

            draw_mesh(i+1);
            assist::gl::DrawTool::drawArrow(Vec3d(),Vec3d(1,0,0)*scale,0.05*scale,Vec4f(1,0,0,1));
            assist::gl::DrawTool::drawArrow(Vec3d(),Vec3d(0,1,0)*scale,0.05*scale,Vec4f(0,1,0,1));
            assist::gl::DrawTool::drawArrow(Vec3d(),Vec3d(0,0,1)*scale,0.05*scale,Vec4f(0,0,1,1));
            assist::gl::DrawTool::resetMaterial();
        }


        glPopMatrix();
        Rigid3d EEF = object->getData().directModel(object->getData().getJoints());
        assist::gl::DrawTool::drawArrow(EEF.getCenter(),EEF.getCenter()+EEF.getOrientation().rotate(Vec3d(1,0,0))*scale,0.05*scale,Vec4f(1,0,0,1));
        assist::gl::DrawTool::drawArrow(EEF.getCenter(),EEF.getCenter()+EEF.getOrientation().rotate(Vec3d(0,1,0))*scale,0.05*scale,Vec4f(0,1,0,1));
        assist::gl::DrawTool::drawArrow(EEF.getCenter(),EEF.getCenter()+EEF.getOrientation().rotate(Vec3d(0,0,1))*scale,0.05*scale,Vec4f(0,0,1,1));

        assist::gl::DrawTool::drawArrow(Vec3d(),Vec3d(1,0,0)*scale,0.05*scale,Vec4f(1,0,0,1));
        assist::gl::DrawTool::drawArrow(Vec3d(),Vec3d(0,1,0)*scale,0.05*scale,Vec4f(0,1,0,1));
        assist::gl::DrawTool::drawArrow(Vec3d(),Vec3d(0,0,1)*scale,0.05*scale,Vec4f(0,0,1,1));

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

}
