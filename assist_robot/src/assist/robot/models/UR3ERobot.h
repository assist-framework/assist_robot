#pragma once

#include <cmath>
#include <assist/robot/RobotModel.h>

namespace assist::robot::models {

struct UR3EModel {


    static constexpr unsigned size() { return 6; }

    static constexpr bool isModified() { return false; }

    static constexpr double getTheta(int i) {
        constexpr double Theta[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        return Theta[i];
    }

    static constexpr double getAlpha(int i) {
        constexpr double Alpha[6] =  {M_PI/2, 0, 0, M_PI/2, -M_PI/2, 0};
        return Alpha[i];
    }

    static constexpr double getOffset(int i) {
        constexpr double Offset[6] = {151.85, 0, 0, 131.05, 85.35, 92.1};
        return Offset[i];
    }

    static constexpr double getLength(int i) {
        constexpr double Length[6] = {0.0, -243.55, -213.2, 0.0, 0.0, 0.0};
        return Length[i];
    }

    static constexpr double getMinValues(int i) {
        constexpr double MinValues[6] = {-360.0 * M_PI / 180.0,
                                         -360.0 * M_PI / 180.0,
                                         -360.0 * M_PI / 180.0,
                                         -360.0 * M_PI / 180.0,
                                         -360.0 * M_PI / 180.0,
                                         -360.0 * M_PI / 180.0};

        return MinValues[i];
    }

    static constexpr double getMaxValues(int i) {
        constexpr double MaxValues[6] = {360.0 * M_PI / 180.0,
                                         360.0 * M_PI / 180.0,
                                         360.0 * M_PI / 180.0,
                                         360.0 * M_PI / 180.0,
                                         360.0 * M_PI / 180.0,
                                         360.0 * M_PI / 180.0};

        return MaxValues[i];
    }


};

class UR3ERobotModel : public TInversibleRobot<UR3EModel> {
public:
    UR3ERobotModel(){}
    //code taken and adapted from https://github.com/Jgocunha/universal-robots-kinematics/tree/main
    bool inverseModel(const Rigid & q, RobotJoints& joints) const override {
        Quat targetOrientation;
        Vector3 targetPosition;
        targetOrientation = q.getOrientation();
        targetPosition = q.getCenter();

        static constexpr unsigned int m_numIkSol = 8;
        static constexpr unsigned int m_numDoF = 6;
        float outIkSols[m_numIkSol][m_numDoF];


        double d[6];
        double a[6];
        bool valid_sol[m_numIkSol];
        for (unsigned i = 0; i < m_numIkSol; i++ ){
            valid_sol[i] = true;
        }
        for (int i = 0; i < 6; i++ ){
            d[i] = UR3EModel::getOffset(i);
            a[i] = UR3EModel::getLength(i);
        }
        RobotTransform T_06; // 0T6

        T_06.setOrientation(targetOrientation);
        T_06.setPosition(targetPosition);

        // Computing theta1.
        Rigid3d r;
        r.getCenter() = {0.0f, 0.0f, -d[5]};
        r.getOrientation() = {0.0f, 0.0f, 0.0f, 1.0f};
        Rigid3d r2 = T_06.mult(r);
        Vector3 P05 = r2.getCenter();
        const float theta1_psi = atan2(P05[1], P05[0]);
        float theta1_phi;
        // There are two possible solutions for theta1, that depend on whether the shoulder joint (joint 2) is left or right.
        float cos_theta1_phi = ( (d[3]) / (sqrt( pow(P05[1], 2) + pow(P05[0], 2) ) ) );
        if ( cos_theta1_phi <-1 || cos_theta1_phi >1 ) return false;
        else  theta1_phi= acos( (d[3]) / (sqrt( pow(P05[1], 2) + pow(P05[0], 2) ) ) );

        for (int i = -4; i < int (m_numIkSol) - 4 ; i++)
        {
            outIkSols[i + 4][0] = (M_PI / 2 + theta1_psi + (i < 0 ? 1 : -1)* theta1_phi); // (i < 0 ? 1 : -1) first 4 theta1 values have positive phi
        }

        for (unsigned int i = 0; i < m_numIkSol; i++)
        {
            // Computing theta5.
             RobotTransform T_01 = getLinkTransformation(0, outIkSols[i][0]);
             RobotTransform T_16 = T_01.inverse() * T_06; // 1T6 = 1T0 * 0T6
            // There are two possible solutions for theta5, that depend on whether the wrist joint is up or down.
            if (i == 0 || i == 1 || i == 4 || i == 5) //(0, 1, 4, 5)
                outIkSols[i][4] =  acos( (T_16(2, 3) - d[3]) / d[5] );
            else
                outIkSols[i][4] = - acos( (T_16(2, 3) - d[3]) / d[5] );

            // Computing theta6.
            if (outIkSols[i][4] == 0 || outIkSols[i][4] == 2 * M_PI) // If theta5 is equal to zero.
            {
                outIkSols[i][5] = 0.0f; // Give arbitrary value to theta6
                valid_sol[i] = false;
            }
            else
            {
                RobotTransform T_61 = T_16.inverse();
                const float sinTheta5 = sin(outIkSols[i][4]);
                outIkSols[i][5] = atan2(-T_61(1, 2) / sinTheta5, T_61(0, 2) / sinTheta5);

            }


            // Computing theta3, theta2, and theta4.
             RobotTransform T_45 = getLinkTransformation(4, outIkSols[i][4]);

            // T_56 = T_55'*T_5'6
             RobotTransform T_56 = getLinkTransformation(5, outIkSols[i][5]);

             RobotTransform T_46 = T_45 * T_56;
             RobotTransform T_14 = T_16 * T_46.inverse();

             float P_14_xy =  sqrtf(pow(T_14(0, 3), 2) + pow(T_14(1, 3), 2));
             float cos_theta3_psi = ((pow(P_14_xy, 2) - pow(a[2], 2) - pow(a[1], 2)) / (-2 * a[1] * a[2]));
             float theta3_psi;
             if ( cos_theta3_psi <-1 || cos_theta3_psi >1 ) valid_sol[i] = false;
             else  theta3_psi = acos(cos_theta3_psi);



            // Elbow up or down
             if (valid_sol[i] == true)
             {
                 if ((i + 1) % 2 == 0)
                 {
                     // Computing theta3.
                     outIkSols[i][2] = M_PI - theta3_psi;
                     // Masking theta3 for CoppeliaSim(invert value for ang > 180).
                     if (outIkSols[i][2] > M_PI)
                         outIkSols[i][2] = outIkSols[i][2] - M_PI * 2;
                     // Computing theta2.
                     outIkSols[i][1] = atan2(-T_14(1, 3), -T_14(0, 3)) - asin((-a[2] * sin(outIkSols[i][2])) / P_14_xy);
                     // Computing theta4.
                      RobotTransform T_12 = getLinkTransformation(1, outIkSols[i][1]);
                      RobotTransform T_23 = getLinkTransformation(2, outIkSols[i][2]);
                      RobotTransform T_03 = T_01 * T_12 * T_23;

                      RobotTransform T_36 = T_03.inverse() * T_06;
                      RobotTransform T_34 = T_36 * T_46.inverse();

                      outIkSols[i][3] = atan2(T_34(1, 0), T_34(0, 0));
                 }
                 else
                 {
                     // Computing theta3.
                     outIkSols[i][2] = M_PI + theta3_psi;
                     // Masking theta3 for CoppeliaSim(invert value for ang > 180).
                     if (outIkSols[i][2] > M_PI)
                         outIkSols[i][2] = outIkSols[i][2] - M_PI *2;
                     // Computing theta2.
                     outIkSols[i][1] = atan2(-T_14(1, 3), -T_14(0, 3)) - asin(-a[2] * sin(outIkSols[i][2]) / P_14_xy);
                     // Computing theta4.
                     RobotTransform T_12 = getLinkTransformation(1, outIkSols[i][1]);
                     RobotTransform T_23 = getLinkTransformation(2, outIkSols[i][2]);
                     RobotTransform T_03 = T_01 * T_12 * T_23;

                     RobotTransform T_36 = T_03.inverse() * T_06;
                     RobotTransform T_34 = T_36 * T_46.inverse();

                     outIkSols[i][3] = atan2(T_34(1, 0), T_34(0, 0));
                 }
             }

        }

        //keep joints closest to currents
        float joints_min_diff = MAXFLOAT;
        int index = -1;
        float tmp = 0;
        for (unsigned j = 0; j<m_numIkSol; j++)
        {

            if (valid_sol[j])
            {
                tmp = 0;
                for (unsigned i = 0; i<6; i++)
                {

                    tmp += abs(outIkSols[j][i]-joints[i]);
                }
                if (tmp < joints_min_diff)
                {
                    joints_min_diff = tmp;
                    index = j;
                }
            }
        }
        if (index > 0)
        {
            for (unsigned i = 0; i<6; i++)
            {
                joints[i] = outIkSols[index][i];
            }
            return true;
        }
        else return false;

    }
};

}

