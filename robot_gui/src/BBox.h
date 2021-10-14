#pragma once

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>

namespace robot {

struct BBox {
    Eigen::Vector3d minBBox;
    Eigen::Vector3d maxBBox;

    BBox() {
        minBBox = Eigen::Vector3d(std::numeric_limits<double>::max(),std::numeric_limits<double>::max(),std::numeric_limits<double>::max());
        maxBBox = Eigen::Vector3d(std::numeric_limits<double>::min(),std::numeric_limits<double>::min(),std::numeric_limits<double>::min());
    }

    void include (double x,double y,double z) {
        if (minBBox[0]>x) minBBox[0] = x;
        if (minBBox[1]>y) minBBox[1] = y;
        if (minBBox[2]>z) minBBox[2] = z;

        if (maxBBox[0]<x) maxBBox[0] = x;
        if (maxBBox[1]<y) maxBBox[1] = y;
        if (maxBBox[2]<z) maxBBox[2] = z;
    }

    void include(const Eigen::Vector3d & P) {
        include(P[0],P[1],P[2]);
    }

    void include(const BBox & bbox) {
        include(bbox.minBBox);
        include(bbox.maxBBox);
    }
};

}
