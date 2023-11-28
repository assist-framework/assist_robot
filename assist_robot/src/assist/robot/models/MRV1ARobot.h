#pragma once

#include <cmath>
#include <assist/robot/RobotModel.h>

namespace assist::robot::models {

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
        if (!MRV1AModel::isModified())
            return false;
        else{
            Quat targetOrientation;
            Vector3 targetPosition;
            targetOrientation = q.getOrientation();
            targetPosition = q.getCenter();

            double d[6];
            double a[6];
            for (int i = 0; i < 6; i++ ){
                d[i] = MRV1AModel::getOffset(i);
                a[i] = MRV1AModel::getLength(i);
            }

            Mat3x3d M ;

            targetOrientation.toMatrix(M);

            double nx = M[0][0], ny = M[1][0], nz = M[2][0];
            double ox = M[0][1], oy = M[1][1], oz = M[2][1];
            double ax = M[0][2], ay = M[1][2], az = M[2][2];
            double Px = targetPosition[0], Py = targetPosition[1], Pz = targetPosition[2];

            //calculate theta1
            joints[0] = atan2((Py-ay*d[5]),(Px-ax*d[5]));

            //calculate theta3
            double C1 = cos(joints[0]), S1 = sin(joints[0]);
            double A = C1*(Px-ax*d[5])+S1*(Py-ay*d[5]);
            double B = -Pz+d[0]+d[5]*az;
            double X = 2*a[1]*a[2];
            double Y = 2*a[1]*d[3];
            double Z = A*A+B*B-a[1]*a[1]-a[2]*a[2]-d[3]*d[3];
            double R = sqrt(X*X+Y*Y);
            double phi = atan2(X,Y);

            //cannot calculate due to the range of Z/R, avoid NaN value
            if (abs(Z/R)>1)
                return false;

            joints[2] = (acos(Z/R)-phi);
            double S3 = sin(joints[2]+M_PI_2), C3 = cos(joints[2]+M_PI_2);

            //calculate theta2
            double K1 = C1*(Px-ax*d[5])+S1*(Py-ay*d[5]);
            double K2 = (d[0]-Pz+az*d[5]);
            double D  = a[2]*C3+d[3]*S3+a[1];
            double S = sqrt(K1*K1+K2*K2);
            double gamma = atan2(K1,K2);

            //cannot calculate due to the range of -D/S, avoid NaN value
            if (abs(-D/S)>1)
                return false;

            joints[1] = acos(-D/S) - gamma;

            //calculate theta4,5,6
            double S23 = sin(joints[1]-M_PI_2)*cos(joints[2]+M_PI_2)+sin(joints[2]+M_PI_2)*cos(joints[1]-M_PI_2);
            double C23 = cos(joints[1]-M_PI_2)*cos(joints[2]+M_PI_2)-sin(joints[1]-M_PI_2)*sin(joints[2]+M_PI_2);

            joints[3] = atan2((ay*C1-ax*S1),(-az*S23+ax*C23*C1+ay*C23*S1));
            joints[4] = acos(az*C23+ax*S23*C1+ay*S23*S1);
            joints[5] = atan2(-(oz*C23+ox*S23*C1+oy*S23*S1),(nz*C23+nx*S23*C1+ny*S23*S1));

            if (joints[5] > 0)
                joints[5]-=M_PI;
            else
                joints[5]+=M_PI;

            return true;
        }

    }

};

}

