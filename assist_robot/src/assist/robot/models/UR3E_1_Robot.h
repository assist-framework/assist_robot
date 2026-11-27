#pragma once

//Specific calibration for UR3e at Icube

#include <cmath>
#include <limits>
#include <assist/robot/RobotModel.h>

namespace assist::robot::models {

struct UR3E_1_Model {


    static constexpr unsigned size() { return 6; }

    static constexpr bool isModified() { return false; }

    static constexpr double getTheta(int i) {
        constexpr double Theta[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        return Theta[i];
    }

    static constexpr double getAlpha(int i) {
        constexpr double Alpha[6] =  {1.5706702326111444, 2.5762870202165174e-05, 0.0057829431965666341, 1.569118866539875, -1.5693690151668593, 0};
        return Alpha[i];
    }

    static constexpr double getOffset(int i) {
        constexpr double Offset[6] = {151.94702756261297, 0, 0, 130.98016282228242, 85.290737642865072, 92.055556170303296};
        return Offset[i];
    }

    static constexpr double getLength(int i) {
        constexpr double Length[6] = {-9.1200051936961399e-05, -243.57767305764155, -213.18639976070436, 0.0, 0.0, 0.0};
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

class UR3E_1_RobotModel : public TInversibleRobot<UR3E_1_Model> {
public:
    UR3E_1_RobotModel(){}
    //code taken and adapted from https://github.com/Jgocunha/universal-robots-kinematics/tree/main
    bool inverseModel(const Rigid & q, RobotJoints& joints) const override {
        Quat targetOrientation;
        Vec3d targetPosition;
        targetOrientation = q.getOrientation();
        targetPosition = q.getCenter();


        float outIkSols[m_numIkSol][m_numDoF];


        double d[6];
        double a[6];
        bool valid_sol[m_numIkSol];
        for (unsigned i = 0; i < m_numIkSol; i++ ){
            valid_sol[i] = true;
        }
        for (unsigned int i = 0; i < size(); i++ ){
            d[i] = UR3E_1_Model::getOffset(i);
            a[i] = UR3E_1_Model::getLength(i);
        }
        RobotTransform T_06; // 0T6

        T_06.setOrientation(targetOrientation);
        T_06.setPosition(targetPosition);

        // Computing theta1.
        Rigid3d r;
        r.getCenter() = {0.0f, 0.0f, -d[5]};
        r.getOrientation() = {0.0f, 0.0f, 0.0f, 1.0f};
        Rigid3d r2 = T_06.mult(r);
        Vec3d P05 = r2.getCenter();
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

        Rigid3d Floor(Vec3d(0,0,100), Quat(0,0,0,1));
        LimitPlane(outIkSols, Floor, valid_sol);

        int index = ChooseSolMinChange(outIkSols, valid_sol, joints);

        if (index > 0)
        {
            for (unsigned i = 0; i<size(); i++)
            {
                joints[i] = outIkSols[index][i];
            }
            return true;
        }
        else return false;

    }


private:
    static constexpr unsigned int m_numIkSol = 8;
    static constexpr unsigned int m_numDoF = 6;

     int ChooseSolMinChange(const float outIkSols[m_numIkSol][m_numDoF], const bool valid_sol[m_numIkSol], const RobotJoints PreviousJoints) const
    {
        // keep the solution with joints as close to previous joints as possible
        float joints_min_diff = (std::numeric_limits<float>::max)();
        int index = -1;
        float tmp = 0;
        for (unsigned j = 0; j<m_numIkSol; j++)
        {

            if (valid_sol[j])
            {
                tmp = 0;
                for (unsigned i = 0; i<size(); i++)
                {

                    tmp += abs(outIkSols[j][i]-PreviousJoints[i]);
                }
                if (tmp < joints_min_diff)
                {
                    joints_min_diff = tmp;
                    index = j;
                }
            }
        }

        return index;

    }

    void LimitPlane(const float outIkSols[m_numIkSol][m_numDoF], Rigid3d Plane, bool* valid_sol) const
    {
        // plane equation : 𝑎𝑥+𝑏𝑦+𝑐𝑧=𝑑
        // n = {a,b,c} is a normal of the plane
        // v = {x,y,z}
        // 𝐧⋅𝐯>𝑑 if and only if 𝐯 is in same half-space as 𝐧
        // 𝐧⋅𝐯=𝑑 if and only if 𝐯 is in the plane through 𝐩 with normal vector 𝐧.
        // 𝐧⋅𝐯<𝑑 if and only if 𝐯 is in the opposite half-space from 𝐧.

        Vec3d Zaxis(0,0,1);
        Vec3d v = Plane.getCenter();
        Vec3d n = Plane.getOrientation().quatVectMult(Zaxis).toEulerVector();
        int d = n.dot(v);
        Rigid T(Vec3d(0,0,0), Quat(0,0,0,1));


        for (unsigned j = 0; j<m_numIkSol; j++)
        {

            if (valid_sol[j])
            {
                T = Rigid(Vec3d(0,0,0), Quat(0,0,0,1));

                for (unsigned i = 0; i<size(); i++)
                {

                    T *= getLinkTransformation(i,outIkSols[j][i]);
                    Vec3d pos = T.getCenter();
                    if(n.dot(pos) < d) valid_sol[j] = false;
                }

            }
        }
    }


};

}

