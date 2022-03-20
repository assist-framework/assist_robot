 #pragma once

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <sofa/core/objectmodel/BaseObject.h>
#include <sofa/type/RigidTypes.h>
#include <sofa/core/objectmodel/DataCallback.h>

namespace ros2::robot {

template<class TMODEL>
class RobotInterface : public sofa::core::objectmodel::BaseObject {
public:
    typedef TMODEL MODEL;

    typedef sofa::type::Vec<MODEL::size(),double> Joint;
    typedef sofa::type::Vec<6,bool> TargetDof;
    typedef sofa::type::Vec<MODEL::size(),bool> JointDof;

    typedef sofa::type::Vector3 Vector3;
    typedef sofa::type::Rigid3dTypes Rigid;
    typedef sofa::type::Quatd Quat;
    typedef sofa::type::Mat3x3d Matrix3d;

    SOFA_CLASS(SOFA_TEMPLATE(RobotInterface,MODEL),sofa::core::objectmodel::BaseObject);

    virtual const Joint & getJoints() const = 0;

    inline Rigid directModel(const Joint & q) {
        Rigid T = Rigid(Vector3(0,0,0), Quat(0,0,0,1));
        for (unsigned i = 0; i < MODEL::size(); i++) {
            T *= getLinkTransformation(i,getJoints()[i]);
        }

        return T;
    }

    inline Rigid getLinkTransformation(unsigned i, double q) {
      double theta = MODEL::getTheta(i);
      double alpha = MODEL::getAlpha(i);
      double offset = MODEL::getOffset(i);
      double length = MODEL::getLength(i);

      const double dh_ct = cos(theta);
      const double dh_st = sin(theta);
      const double dh_ca = cos(alpha);
      const double dh_sa = sin(alpha);
      const double dh_a = offset;
      const double dh_d = length;

      const double ct = cos(q);
      const double st = sin(q);

      Matrix3d M;
      Vector3 position;

      if (! MODEL::isModified()) { //// THIS IS THE NORMAL VERSION OF DH
        M(0,0) =  dh_ct*ct + (-dh_st*dh_ca)*st;
        M(0,1) = -dh_ct*st + (-dh_st*dh_ca)*ct;
        M(0,2) =  dh_st*dh_sa;

        M(1,0) =  dh_st*ct + (dh_ct*dh_ca)*st;
        M(1,1) = -dh_st*st + (dh_ct*dh_ca)*ct;
        M(1,2) = -dh_ct*dh_sa;

        M(2,0) =  0*ct + dh_sa*st;
        M(2,1) = -0*st + dh_sa*ct;
        M(2,2) =  dh_ca;

        position[0] =  dh_a*dh_ct;
        position[1] =  dh_a*dh_st;
        position[2] =  dh_d;
      } else { //// THIS IS THE MODIFIED VERSION OF DH
        M(0,0) =   ct*dh_ct - st*dh_st;
        M(0,1) = -(st * dh_ct + dh_st*ct) * dh_ca;
        M(0,2) =  (st * dh_ct + dh_st*ct) * dh_sa;

        M(1,0) = st * dh_ct + dh_st*ct;
        M(1,1) =  (ct*dh_ct - st*dh_st) * dh_ca;
        M(1,2) = -(ct*dh_ct - st*dh_st) * dh_sa;

        M(2,0) = 0;
        M(2,1) = dh_sa;
        M(2,2) = dh_ca;

        position[0] = dh_d * (ct * dh_ct - st * dh_st);
        position[1] = dh_d * (st * dh_ct + dh_st * ct);
        position[2] = dh_a;
      }

      ///THE FOLLOWING IS EQUIVALENT TO THE PREVIOUS ONE BUT MORE EFFICIENT ==> IT SHOULD BE THE FINAL CODE

//      double dhm_ct = cos(q + theta);
//      double dhm_st = sin(q + theta);

//      M(0,0) = dhm_ct;
//      M(0,1) = -dhm_st * dh_ca;
//      M(0,2) = dhm_st * dh_sa;

//      M(1,0) = dhm_st;
//      M(1,1) = dhm_ct * dh_ca;
//      M(1,2) = -dhm_ct * dh_sa;

//      M(2,0) = 0;
//      M(2,1) = dh_sa;
//      M(2,2) = dh_ca;

//      position[0] = dh_d * dhm_ct;
//      position[1] = dh_d * dhm_st;
//      position[2] = dh_a;

//      for (unsigned j=0;j<3;j++) {
//          for (unsigned i=0;i<3;i++)
//              std::cout << M(j,i) << " ";
//          std::cout << std::endl;
//      }

//      std::cout << std::endl;
//      std::cout << std::endl;

      Quat orientation;
      orientation.fromMatrix(M);

      return Rigid(position,orientation);
  }
};

}
