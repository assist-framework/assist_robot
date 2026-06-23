#pragma once

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmaybe-uninitialized"
#endif

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic pop
#endif


#include <assist/core/type/RigidTypes.h>
#include <assist/core/type/vector.h>
#include <concepts>
#include <iomanip>


namespace assist::robot::transform {


    class RobotTransform : public Mat4x4d {
    public:
        RobotTransform() {
            identity();
        }

        RobotTransform(const Mat4x4d m) {
            for (unsigned i=0;i<4;i++) {
                for (unsigned j=0;j<4;j++) {
                    elems[i][j] = m[i][j];
                }
            }
        }

        RobotTransform(const Rigid3d t) {
            identity();
            Mat3x3d orientation;
            const Vec3d & position = t.getCenter();
            t.getOrientation().toMatrix(orientation);

            for (unsigned i=0;i<3;i++) {
                Vec4d res;

                res[0] = elems[i][0]*orientation[0][0] + elems[i][1]*orientation[1][0] + elems[i][2]*orientation[2][0];
                res[1] = elems[i][0]*orientation[0][1] + elems[i][1]*orientation[1][1] + elems[i][2]*orientation[2][1];
                res[2] = elems[i][0]*orientation[0][2] + elems[i][1]*orientation[1][2] + elems[i][2]*orientation[2][2];

                res[3] = elems[i][0]*position[0] + elems[i][1]*position[1] + elems[i][2]*position[2] + elems[i][3];
//              res[3] *= 1.0/elems[3][3];

                elems[i][0] = res[0];
                elems[i][1] = res[1];
                elems[i][2] = res[2];
                elems[i][3] = res[3];
            }
        }

        Rigid3d invmult(const Rigid3d & r) const {
            Rigid3d res;
            RobotTransform inverse;
            inverse = this->inverted();
            res = inverse.mult(r);
            return res;
        }

        Rigid3d mult(const Rigid3d & r) const {
            Mat3x3d orientation;
            const Vec3d & position = r.getCenter();
            r.getOrientation().toMatrix(orientation);

            Mat3x3d orientation_res;
            Vec3d position_res;

            for (unsigned i=0;i<3;i++) {

                orientation_res[i][0] = elems[i][0]*orientation[0][0] + elems[i][1]*orientation[1][0] + elems[i][2]*orientation[2][0];
                orientation_res[i][1] = elems[i][0]*orientation[0][1] + elems[i][1]*orientation[1][1] + elems[i][2]*orientation[2][1];
                orientation_res[i][2] = elems[i][0]*orientation[0][2] + elems[i][1]*orientation[1][2] + elems[i][2]*orientation[2][2];


                position_res[i] = elems[i][0]*position[0] + elems[i][1]*position[1] + elems[i][2]*position[2] + elems[i][3];
                if(elems[3][3]!= 0) position_res[i] /= elems[3][3];
                else position_res[i]=0;
            }
            Quat quat;
            quat.fromMatrix(orientation_res);
            Rigid3d res = Rigid3d(position_res,quat);
            return res;

        }

        void setPosition(Vec3d position)
        {
            elems[0][3] = position[0];
            elems[1][3] = position[1];
            elems[2][3] = position[2];
        }

        void setOrientation(Quat quat)
        {
            Mat3x3d orientation;
            quat.toMatrix(orientation);
            for (unsigned i=0;i<3;i++)
            {
                for (unsigned j=0;j<3;j++)
                {
                    elems[i][j] = orientation[i][j];
                }
            }
        }

        void setScale(double scale)
        {
            elems[3][3] = scale;
        }

        double getScale() const
        {
            return elems[3][3];
        }


        Vec3d getPosition() const
        {
            Vec3d position;
            position[0] = elems[0][3];
            position[1] = elems[1][3];
            position[2] = elems[2][3];
            return position;
        }

        Quat getOrientation() const
        {
            Quat quat;
            Mat3x3d orientation;

            for (unsigned i=0;i<3;i++)
            {
                for (unsigned j=0;j<3;j++)
                {
                     orientation[i][j] = elems[i][j];
                }
            }
            quat.fromMatrix(orientation);
            return quat;
        }

        void apply_transform(const Rigid3d & t) {
            Mat3x3d orientation;
            const Vec3d & position = t.getCenter();
            t.getOrientation().toMatrix(orientation);

            for (unsigned i=0;i<3;i++) {
                Vec4d res;

                res[0] = elems[i][0]*orientation[0][0] + elems[i][1]*orientation[1][0] + elems[i][2]*orientation[2][0];
                res[1] = elems[i][0]*orientation[0][1] + elems[i][1]*orientation[1][1] + elems[i][2]*orientation[2][1];
                res[2] = elems[i][0]*orientation[0][2] + elems[i][1]*orientation[1][2] + elems[i][2]*orientation[2][2];

                res[3] = elems[i][0]*position[0] + elems[i][1]*position[1] + elems[i][2]*position[2] + elems[i][3];
//              res[3] *= 1.0/elems[3][3];

                elems[i][0] = res[0];
                elems[i][1] = res[1];
                elems[i][2] = res[2];
                elems[i][3] = res[3];
            }

            //last line remains elemts[i][j] = 0 0 0 w
        }

        Vec3d transform_pos(const Vec3d & p) const {
            Vec3d res;
            res[0] = elems[0][0]*p[0] + elems[0][1]*p[1] + elems[0][2]*p[2] + elems[0][3];
            res[1] = elems[1][0]*p[0] + elems[1][1]*p[1] + elems[1][2]*p[2] + elems[1][3];
            res[2] = elems[2][0]*p[0] + elems[2][1]*p[1] + elems[2][2]*p[2] + elems[2][3];
            if(elems[3][3]!= 0) res /= elems[3][3];
            else res *= 0;

            return res;
        }

        friend inline std::istream& operator >> ( std::istream& in, RobotTransform & t) {
            for (unsigned i=0;i<4;i++) {
                for (unsigned j=0;j<4;j++) {
                    in >> t[i][j];
                }
            }
            return in;
        }

        friend inline std::ostream& operator << (std::ostream& out, const RobotTransform & t) {
            for (unsigned i=0;i<4;i++) {
                for (unsigned j=0;j<4;j++) {
                    out << t[i][j] << " ";
                }
                out << std::endl;
            }
            return out;
        }

        void operator=(const Mat4x4d& m)
        {
            for (unsigned i=0;i<4;i++) {
                for (unsigned j=0;j<4;j++) {
                    elems[i][j] = m[i][j];
                }
            }
        }


    };




}

namespace assist::robot {

    typedef transform::RobotTransform RobotTransform;

    class RobotJoints : public Eigen::VectorXd {
    public:

        RobotJoints() : Eigen::VectorXd() {}

        RobotJoints(Eigen::VectorXd x) : Eigen::VectorXd(x) {}

        // void operator=(Eigen::VectorXd & x) { *this = x; }

//        operator Eigen::VectorXd() const { return *this; }

        friend inline std::istream& operator >> ( std::istream& in, RobotJoints & rob) {
            std::vector<double> joint_tmp;
            while (!in.eof()) {
                double v;
                in>>v;

                if(!in.fail())
                    joint_tmp.push_back(v);
                else break;
            }

            rob.resize(joint_tmp.size());
            for (unsigned i=0;i<joint_tmp.size();i++) rob[i] = joint_tmp[i];

            return in;
        }

        friend inline std::ostream& operator << (std::ostream& out, const RobotJoints & rob) {
            for (unsigned i=0;i<rob.size();i++) {
                out << rob[i] ;

                if(i<(rob.size()-1)) out << " ";
            }
            return out;
        }
    };

	typedef typename Eigen::VectorX<bool> bJoints;



	template<class MODEL>
	Rigid getLinkTransformation(unsigned i, double q)
	{
		double theta = MODEL::getTheta(i);
		double alpha = MODEL::getAlpha(i);
		double offset = MODEL::getOffset(i);
		double length = MODEL::getLength(i);

//		const double dh_ct = cos(theta);
//		const double dh_st = sin(theta);
		const double dh_ca = cos(alpha);
		const double dh_sa = sin(alpha);


		const double ct = cos(theta + q);
		const double st = sin(theta + q);

		Mat3x3d M;
        Vec3d position;

		if (! MODEL::isModified())
		{ //// THIS IS THE NORMAL VERSION OF DH
            const double dh_a = length;
            const double dh_d = offset;
			M(0,0) =  ct;
			M(0,1) = -st*dh_ca;
			M(0,2) =  st*dh_sa;

			M(1,0) =  st;
			M(1,1) =  ct*dh_ca;
			M(1,2) = -ct*dh_sa;

			M(2,0) =  0;
			M(2,1) =  dh_sa;
			M(2,2) =  dh_ca;

            position[0] =  dh_a*ct;
            position[1] =  dh_a*st;
            position[2] =  dh_d;
		}
		else
		{ //// THIS IS THE MODIFIED VERSION OF DH
            const double dhm_d = length;
            const double dhm_r = offset;
			M(0,0) =   ct ;
			M(0,1) =  -st;
			M(0,2) =  0;

			M(1,0) =  dh_ca * st;
			M(1,1) =  dh_ca * ct;
			M(1,2) = -dh_sa;

			M(2,0) = dh_sa * st;
			M(2,1) = dh_sa * ct;
			M(2,2) = dh_ca;

            position[0] = dhm_d;
            position[1] = -dhm_r * dh_sa;
            position[2] = dhm_r * dh_ca;
		}

		Quat orientation;
		orientation.fromMatrix(M);

		return Rigid(position,orientation);
	}

	template<class MODEL>
    Rigid directModel(const RobotJoints & q)
	{
        Rigid T = Rigid(Vec3d(0,0,0), Quat(0,0,0,1));
        if(q.size() == MODEL::size())
        {
            for (unsigned i = 0; i < MODEL::size(); i++)
                T *= getLinkTransformation<MODEL>(i,q[i]);
        }

		return T;
	}



}

