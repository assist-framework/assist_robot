#pragma once

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <ros2/flow/gl/visual/VisualModel.h>

#include <ros2/flow/gl/visual/VisualParams.h>

#include <ros2/flow/type/RigidTypes.h>
#include <ros2/robot/RigidRobot.h>
#include <GL/gl.h>



namespace ros2::robot
{


class RigidViewer : public flow::gl::VisualModel<RigidRobot>
{
public:

	ros2::flow::Params<double> d_scale;

	RigidViewer(ros2::flow::BaseDataContainer * robot)
	: flow::gl::VisualModel<RigidRobot>(robot)
	, d_scale(initParams(&d_scale,1.0,"scale","Scale used for the drawing")){};

	virtual void draw(RigidRobot * obj)
	{
		Rigid3d EEF = obj->getEEF();
		double scale = d_scale.getValue();

		ros2::flow::gl::DrawTool::drawTool()->drawArrow(EEF.getCenter(),EEF.getCenter()+EEF.getOrientation().rotate(Vec3d(1,0,0))*scale,0.05*scale,Vec4f(1,0,0,1));
		ros2::flow::gl::DrawTool::drawTool()->drawArrow(EEF.getCenter(),EEF.getCenter()+EEF.getOrientation().rotate(Vec3d(0,1,0))*scale,0.05*scale,Vec4f(0,1,0,1));
		ros2::flow::gl::DrawTool::drawTool()->drawArrow(EEF.getCenter(),EEF.getCenter()+EEF.getOrientation().rotate(Vec3d(0,0,1))*scale,0.05*scale,Vec4f(0,0,1,1));
	}

	virtual void computeBBox(RigidRobot * obj, flow::gl::BoundingBox * bbox)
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

