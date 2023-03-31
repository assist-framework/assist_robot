#pragma once

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <assist/gl/visual/VisualModel.h>

#include <assist/gl/visual/VisualParams.h>

#include <assist/core/type/RigidTypes.h>
#include <assist/robot/data/RigidRobot.h>
#include <GL/gl.h>



namespace assist::robot
{


class RigidViewer : public gl::VisualModel<RigidRobot>
{
public:

	assist::core::Params<double> d_scale;

	RigidViewer(assist::core::BaseDataContainer * robot)
	: gl::VisualModel<RigidRobot>(robot)
	, d_scale(initParams(&d_scale,1.0,"scale","Scale used for the drawing")){};

	virtual void draw(RigidRobot * obj)
	{
		Rigid3d EEF = obj->getEEF();
		double scale = d_scale.getValue();

		assist::gl::DrawTool::drawTool()->drawArrow(EEF.getCenter(),EEF.getCenter()+EEF.getOrientation().rotate(Vec3d(1,0,0))*scale,0.05*scale,Vec4f(1,0,0,1));
		assist::gl::DrawTool::drawTool()->drawArrow(EEF.getCenter(),EEF.getCenter()+EEF.getOrientation().rotate(Vec3d(0,1,0))*scale,0.05*scale,Vec4f(0,1,0,1));
		assist::gl::DrawTool::drawTool()->drawArrow(EEF.getCenter(),EEF.getCenter()+EEF.getOrientation().rotate(Vec3d(0,0,1))*scale,0.05*scale,Vec4f(0,0,1,1));
	}

	virtual void computeBBox(RigidRobot * obj, gl::BoundingBox * bbox)
	{
		Rigid3d EEF = obj->getEEF();
		double scale = d_scale.getValue();

		bbox->include(EEF.getCenter());
		bbox->include(EEF.getCenter()+EEF.getOrientation().rotate(Vec3d(1,0,0))*scale);
		bbox->include(EEF.getCenter()+EEF.getOrientation().rotate(Vec3d(0,1,0))*scale);
		bbox->include(EEF.getCenter()+EEF.getOrientation().rotate(Vec3d(0,0,1))*scale);

	}
};

}

