#pragma once

//Factory calibration of the UR3e at Icube, read from the robot itself (primary interface, KinematicsInfo package)
//Robot 10.0.10.101, kinematics checksum (3020961394, 3023277020, 874647425, 3050080547, 3049172878, 3048815806)
//
//Raw DH parameters given by the controller (theta offsets in rad, a and d in mm, alpha in rad):
//  theta = {1.3309226218338743e-07, 1.4934935590332916, 5.043050758169458, -0.25336424152979214, -6.011799764601977e-08, 8.172855154686513e-09}
//  a     = {-0.0912000519369614, -18.810088765426975, -206.56985147316274, 0.19164497864616423, -0.08437601813344489, 0.0}
//  d     = {151.94702756261296, 727943.6277488779, -718989.7448337562, -8823.100685134517, 85.29085764165372, 92.05564993902317}
//  alpha = {1.5706702326111444, 0.00033361138386793845, 0.005973660420381505, 1.569118866539875, -1.5722236384229338, 0.0}
//
//With these raw values the nearly parallel axes 2, 3 and 4 put the intermediate DH frames hundreds of meters away
//(the offsets only cancel at frame 4), so the meshes of the arm cannot be drawn. The chain below is the same
//kinematics re-written link by link: link i = Rz(q_i) * B_i, where each frame has been slid along and rotated about
//its own joint axis (which does not change the kinematics) to sit as close as possible to the nominal UR3e frame.
//  - direct model identical to the raw parameters (difference < 1e-9 mm),
//  - intermediate frames within 1 mm and 0.35 deg of the nominal ones, so the UR3e meshes are drawn in place.
//There is no closed-form inverse model: use InverseIterativeRobot.

#include <cmath>
#include <assist/robot/RobotModel.h>

namespace assist::robot::models {

class UR3E_ICube_RobotModel : public RobotModel {
public:
    UR3E_ICube_RobotModel(){}

    unsigned size() const override { return 6; }

    // link i = Rz(q) * B_i, with B_i the fixed transform of the link (rotation row by row, translation in mm)
    Rigid getLinkTransformation(unsigned i, double q) const override {
        const double * R = LINKS[i].rotation;
        const double * t = LINKS[i].translation;
        const double c = cos(q);
        const double s = sin(q);

        Mat3x3d M;
        for (unsigned col = 0; col < 3; col++) {
            M(0,col) = c * R[col] - s * R[3 + col];
            M(1,col) = s * R[col] + c * R[3 + col];
            M(2,col) = R[6 + col];
        }

        Vec3d position(c * t[0] - s * t[1], s * t[0] + c * t[1], t[2]);

        Quat orientation;
        orientation.fromMatrix(M);

        return Rigid(position, orientation);
    }

    Rigid directModel(const RobotJoints & q) const override {
        Rigid T = Rigid(Vec3d(0,0,0), Quat(0,0,0,1));
        if (q.size() == size()) {
            for (unsigned i = 0; i < size(); i++) T *= getLinkTransformation(i, q[i]);
        }
        return T;
    }

    std::tuple<double,double> getJointLimit(int ) const override {
        return std::make_tuple(-2.0 * M_PI, 2.0 * M_PI);
    }

private:
    struct Link {
        double rotation[9];
        double translation[3];
    };

    static constexpr Link LINKS[6] = {
        {{0.9999999999999911, 3.2311742677852644e-27, 1.3309226112532065e-07, 1.3309226006725426e-07, 0.0001260941834181193, -0.9999999920501196, -1.6782159985868416e-11, 0.9999999920501285, 0.0001260941834181182}, {-0.09120005193858893, 1.2222473158244909e-05, 151.94702756107026}},
        {{0.9999999446835993, -3.4290109072204715e-12, 0.00033261509021485607, 8.572727040018729e-09, 0.9999999996681235, -2.576340580493592e-05, -0.0003326150901043806, 2.576340723121542e-05, 0.9999999443517228}, {-243.577673058189, 0.0003932735272300647, 9.634299203753471e-06}},
        {{0.9999988789963657, -1.9242601563595602e-06, 0.0014973317298688765, 1.0583193117764356e-05, 0.9999832787081737, -0.005782922448621741, -0.0014972955647008055, 0.005782931812495516, 0.999982157743649}, {-213.38263777173813, 0.0029648209753716515, -0.06990989213227294}},
        {{0.9999983253520791, -0.0018300713176127824, -1.1489544187557616e-05, -8.419638322518656e-06, 0.0016774776860515412, -0.9999985929978714, 0.0018300880161525406, 0.9999969184490446, 0.0016774594683284234}, {0.19165238160380055, 0.6443192567100765, 131.0513327609582}},
        {{0.9999983252407556, -8.41964159250785e-06, 0.0018301488446619617, -0.0018301589978731575, -0.0014272981245108457, 0.9999973066654262, -5.80745090203434e-06, -0.9999989813740678, -0.0014273111434129364}, {-0.0837554426226619, 0.3391610184305853, 85.93469613764562}},
        {{0.9999999999831843, 5.799283962407974e-06, 0.0, -5.799283962407974e-06, 0.9999999999831843, 0.0, 0.0, 0.0, 1.0}, {0.0, 0.0, 91.71664242836134}},
    };
};

}
