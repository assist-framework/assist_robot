#pragma once

#include <cmath>
#include <assist/robot/RobotModel.h>

namespace assist::robot::robots {

struct MRV1AModel {

	static constexpr unsigned size()
	{
		return 6;
	}

	static constexpr bool isModified()
	{
		return false;
	}

	static double getTheta(int i)
	{
		constexpr static double Theta[6] = {0.0, -M_PI / 2, M_PI / 2, 0.0, 0.0, 0.0};
		return Theta[i];
	}

	static double getAlpha(int i)
	{
		constexpr static double Alpha[6] = {-M_PI / 2, 0.0, M_PI / 2, -M_PI / 2, M_PI / 2, 0.0};
		return Alpha[i];
	}

	static double getOffset(int i)
	{
		constexpr static double Offset[6] = {300.0, 0.0, 0.0, 160.0, 0.0, 72.0};
		return Offset[i];
	}

	static double getLength(int i)
	{
		constexpr static double Length[6] = {0.0, 250.0, -90.0, 0.0, 0.0, 0.0};
		return Length[i];
	}

	static double getMinValues(int i)
	{
		constexpr static double MinValues[6] = {-150.0 * M_PI / 180.0, -42.0 * M_PI / 180.0, 60.0 * M_PI / 180.0,
												-160.0 * M_PI / 180.0, -90.0 * M_PI / 180.0, -200.0 * M_PI / 180.0};

		return MinValues[i];
	}

	static double getMaxValues(int i)
	{
		constexpr static double MaxValues[6] = {150.0 * M_PI / 180.0, 80.0 * M_PI / 180.0, 155.0 * M_PI / 180.0,
												160.0 * M_PI / 180.0, 90.0 * M_PI / 180.0, 200.0 * M_PI / 180.0};

		return MaxValues[i];
	}



};

class MRV1ARobotModel : public TInversibleRobot<MRV1AModel> {
public:
    MRV1ARobotModel() {}

    bool inverseModel(const Rigid & q, RobotJoints& joints) const override {
//        bJoints targetDofs = Eigen::VectorX<bool>::Ones(size());
//        Joints d_x = Eigen::VectorXd::Ones(size())*0.001;

//        return iterativeInverseModel<MRV1AModel>(q.getCenter(), q.getOrientation(),
//                                                 joints, targetDofs,
//                                                 Vec6b(true,true,true,true,true,true),
//                                                 d_x, 100, 0.001, 0.0001);
        return false;
    }

};

}

