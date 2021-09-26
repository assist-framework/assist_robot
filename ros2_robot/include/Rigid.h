#pragma once

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <set>
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>

namespace robot {

struct Rigid {
    Eigen::Vector3d center;
    Eigen::Quaterniond orientation;

    Rigid(const Eigen::Vector3d & c, const Eigen::Quaterniond & o)
    : center(c), orientation(o) {}

    void operator*=(const Rigid & R) {
        Eigen::Matrix4d T1 = this->transform();
        Eigen::Matrix4d T2 = R.transform();

        Eigen::Matrix4d T3=T1*T2;

        Eigen::Matrix3d M;
        for (unsigned j=0;j<3;j++) {
            center(j)=T3(j,3);
            for (unsigned i=0;i<3;i++)
                M(j,i) = T3(j,i);
        }

        orientation=Eigen::Quaterniond(M);
        orientation.normalize();
    }

    std::shared_ptr<rclcpp::Subscription<Rigid>> & operator=(const std::shared_ptr<rclcpp::Subscription<Rigid>> & R) {
//        center=R.center;
//        orientation=R.orientation;
    }

    Eigen::Matrix4d transform() const {
        Eigen::Matrix4d res;

        Eigen::Matrix3d M = orientation.toRotationMatrix();
        for (unsigned j=0;j<3;j++)
            for (unsigned i=0;i<3;i++)
                res(j,i) = M(j,i);

        for (unsigned j=0;j<3;j++) {
            res(j,3)=center(j);
            res(3,j)=0.0;
        }

        res(3,3)=1;

        return res;
    }

    void writeOpenGlMatrix(double * res) const {
      Eigen::Matrix3d M = orientation.toRotationMatrix();
      for (unsigned j=0;j<3;j++) {
          res[3*4+j]=center(j);
          res[j*4+3]=0;
          for (unsigned i=0;i<3;i++)
              res[i*4+j] = M(j,i);
      }
      res[3*4+3]=1;
    }

};

}
