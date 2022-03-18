#pragma once

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <sofa/core/objectmodel/BaseObject.h>
#include <sofa/type/RigidTypes.h>
#include <GL/gl.h>
#include <sofa/core/objectmodel/DataCallback.h>

namespace ros2::robot {

template<class MODEL>
class RobotViewer : public sofa::core::objectmodel::BaseObject {
public:
    typedef sofa::type::Vec<MODEL::size(),double> Joint;
    typedef sofa::type::Vec<6,bool> TargetDof;
    typedef sofa::type::Vec<MODEL::size(),bool> JointDof;

    typedef sofa::type::Vector3 Vector3;
    typedef sofa::type::Rigid3dTypes Rigid;
    typedef sofa::type::Quatd Quat;
    typedef sofa::type::Mat3x3d Matrix3d;

    virtual const Joint & getJoints() const = 0;

    void internalBBox(sofa::type::BoundingBox & res, unsigned meshId, const Rigid & M1) {
        const double * X = MODEL::getMeshPositions(meshId);
        unsigned szX = MODEL::getMeshPositionSize(meshId);

        for (unsigned j=0;j<szX;j+=3) {
            Vector3 pos(X[j],X[j+1],X[j+2]);
            Vector3 pos_in_space = M1.getOrientation().rotate(pos) + M1.getCenter();
            res.include(sofa::type::Vector3(pos_in_space[0],pos_in_space[1],pos_in_space[2]));
        }
    }

    void computeBBox(sofa::type::BoundingBox & bbox) override {
        Rigid T;

        internalBBox(bbox,0,T);
        for (unsigned i=0;i<MODEL::size();i++) {
            Rigid M1 = directModel(getJoints());

            T.getCenter() = T.getCenter() + T.getOrientation().rotate(M1.getCenter());
            T.getOrientation() = T.getOrientation() * M1.getOrientation();

            internalBBox(bbox,i+1,T);
        }
    }

    void draw_mesh(unsigned meshId) {
        const double * position = MODEL::getMeshPositions(meshId);
        unsigned ntriangles = MODEL::getMeshTriangleSize(meshId);
        const unsigned * triangles = MODEL::getMeshTriangles(meshId);

        glVertexPointer(3, GL_DOUBLE, 0, position);
        glDrawElements(GL_TRIANGLES, ntriangles, GL_UNSIGNED_INT, triangles);
    }

    void draw(const sofa::core::visual::VisualParams * /*flag*/) override {
        glMatrixMode(GL_MODELVIEW);
        glPushMatrix();

//          glDisable(GL_LIGHTING);
        glEnable(GL_LIGHTING);
//        glEnable(GL_CULL_FACE);
//        glDisable(GL_LIGHTING);
//        glDisable(GL_CULL_FACE);

        glColor3f(1.0,1.0,1.0);

        draw_mesh(0);
        for (unsigned i=0;i<MODEL::size();i++) {
            Rigid M1 = getLinkTransformation(i,getJoints()[i]);

            double N[4][4];
            M1.writeOpenGlMatrix((double*)N);
            glMultMatrixd((double*)N);
            draw_mesh(i+1);
        }

        glPopMatrix();
//        glDisable(GL_LIGHTING);
    }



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
