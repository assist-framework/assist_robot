#pragma once

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <assist/gl/visual/VisualModel.h>
#include <assist/gl/visual/DrawTool.h>


#include <assist/core/type/RigidTypes.h>
#include <assist/robot/robots/RigidRobot.h>
#include <GL/gl.h>

#include <assist/robot/RobotDrawer.h>


namespace assist::robot {

struct RigidModelMesh {

    constexpr unsigned size() { return 0; }

    constexpr static const double * positions[0] = {  };

    constexpr static unsigned n_positions[0] = { };

    constexpr static const unsigned * triangles[0] = { };

    constexpr static unsigned n_triangles[0] = { };

    static const double * getMeshPositions(int meshId) {
        return positions[meshId];
    }

    static unsigned getMeshPositionSize(int meshId) {
        return n_positions[meshId];
    }

    static const unsigned * getMeshTriangles(int meshId)
    {
        return triangles[meshId];
    }

    static unsigned  getMeshTriangleSize(int meshId)
    {
        return n_triangles[meshId];
    }
};



//class RigidViewer : public gl::VisualModel<RobotDrawer<RigidRobot> >
//{
//public:

//	assist::core::Params<double> d_scale;

//	RigidViewer()
//    : d_scale(initParams(&d_scale,1.0,"scale","Scale used for the drawing")){}

//    virtual void draw(RobotDrawer<RigidRobot> * obj,gl::BaseCamera * /*c*/)
//	{
//		Rigid3d EEF = obj->getData().getEEF();
//		double scale = d_scale.getValue();

//		assist::gl::DrawTool::drawArrow(EEF.getCenter(),EEF.getCenter()+EEF.getOrientation().rotate(Vec3d(1,0,0))*scale,0.05*scale,Vec4f(1,0,0,1));
//		assist::gl::DrawTool::drawArrow(EEF.getCenter(),EEF.getCenter()+EEF.getOrientation().rotate(Vec3d(0,1,0))*scale,0.05*scale,Vec4f(0,1,0,1));
//		assist::gl::DrawTool::drawArrow(EEF.getCenter(),EEF.getCenter()+EEF.getOrientation().rotate(Vec3d(0,0,1))*scale,0.05*scale,Vec4f(0,0,1,1));
//	}

//	virtual void computeBBox(RobotDrawer<RigidRobot> * obj, gl::BoundingBox  & bbox)
//	{
//		Rigid3d EEF = obj->getData().getEEF();
//		double scale = d_scale.getValue();

//		bbox.include(EEF.getCenter());
//		bbox.include(EEF.getCenter()+EEF.getOrientation().rotate(Vec3d(1,0,0))*scale);
//		bbox.include(EEF.getCenter()+EEF.getOrientation().rotate(Vec3d(0,1,0))*scale);
//		bbox.include(EEF.getCenter()+EEF.getOrientation().rotate(Vec3d(0,0,1))*scale);

//	}


//    virtual void computeBBox(assist::gl::BoundingBox & bbox) override { computeBBox(this->getThis(),bbox); }

//    virtual void draw(gl::BaseCamera * c) override { draw(this->getThis(),c); }


//};

}

