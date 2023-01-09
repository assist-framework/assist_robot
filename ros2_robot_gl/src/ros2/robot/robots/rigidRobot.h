#pragma once

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <ros2/flow/gl/VisualModel.h>
#include <ros2/flow/gl/VisualParams.h>
#include <ros2/flow/type/RigidTypes.h>
#include <ros2/robot/RigidRobot.h>
#include <GL/gl.h>



namespace ros2::robot
{


class RigidViewer : public flow::gl::VisualModel<RigidRobot>
{
public:
	RigidViewer(ros2::flow::BaseDataContainer * robot) : flow::gl::VisualModel<RigidRobot>(robot) {};

	virtual void draw(RigidRobot * obj)
	{
		Rigid3d EEF = obj->getEEF();
		double scale = 80;

		ros2::flow::gl::DrawTool::drawTool()->drawArrow(EEF.getCenter(),EEF.getCenter()+EEF.getOrientation().rotate(Vec3d(1,0,0))*scale,0.05*scale,Vec4f(1,0,0,1));
		ros2::flow::gl::DrawTool::drawTool()->drawArrow(EEF.getCenter(),EEF.getCenter()+EEF.getOrientation().rotate(Vec3d(0,1,0))*scale,0.05*scale,Vec4f(0,1,0,1));
		ros2::flow::gl::DrawTool::drawTool()->drawArrow(EEF.getCenter(),EEF.getCenter()+EEF.getOrientation().rotate(Vec3d(0,0,1))*scale,0.05*scale,Vec4f(0,0,1,1));
	}

	virtual void computeBBox(RigidRobot * obj, flow::gl::BoundingBox * /*boox*/)
	{

	}
};

}

