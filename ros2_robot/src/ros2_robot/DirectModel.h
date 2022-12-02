#pragma once

#include <ros2/flow/model/Base.h>
#include <ros2/flow/model/TaskNode.h>
#include <ros2_robot/ToolBox.h>
#include <ros2_robot/RobotInterface.h>


namespace ros2::robot {

class DirectModel : public flow::TaskNode
{
public:
	flow::DataLinkIn<Joints> d_joints;
	flow::DataLinkIn<Rigid> d_eefPose;
	flow::DataLinkInOut<RobotInterface> d_robot;

	DirectModel()
	: d_eefPose (initLink(&d_eefPose,"eefPose", "Volumic image input"))
	, d_joints(initLink(&d_eefPose,"joints", "2D image output"))
	, d_robot(initLink(&d_robot,"robot", "2D image output"))
	{
//		d_imageIn.addOption(flow::LinkOption::REQUIRED);
//		d_imageOut.addOption(flow::LinkOption::REQUIRED);
//
//		d_id.addCallback([=](){
//			if((!d_imageIn.isSatisfied()) || (!d_imageOut.isSatisfied()))
//			{
//				std::cout<<"Link option not satisfied !!"<<std::endl;
//				return;
//			}
//			this->execute();
//		});
	}

	virtual void execute() override
	{

//		auto imageIn = d_imageIn->getValue();
//		std::vector<unsigned char > temp;
//
//		unsigned id = std::max(std::min(d_id.getValue(),d_imageIn->getValue().depth()),(unsigned) 1);
//		if(d_imageIn->getValue().depth() == 0)
//		{
//			d_imageOut->setValue(BufferImageData(0,0,0,0,temp));
//			return;
//		};
//
//		unsigned nbuchar = imageIn.width()*imageIn.height()*imageIn.channels()*1;
//		temp.resize(nbuchar);
//
//		memcpy(temp.data(),imageIn.data(id-1), nbuchar*sizeof(unsigned char));
//		d_imageOut->setValue(BufferImageData(imageIn.width(),imageIn.height(),imageIn.channels(),1,temp));

	}
};
}
