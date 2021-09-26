//#pragma once

//#include <string>
//#include <iostream>
//#include <filesystem>

//#include <vector>
//#include <iostream>
//#include <math.h>

//#include <Eigen/Core>
//#include <Eigen/Dense>
//#include <Eigen/Geometry>

//#include <limits>

//#define EQUALITY_THRESHOLD 1e-6

//namespace robot {

//template<class T, int N>
//struct TVec {
//    T & operator[](int i) { return data[i]; }
//    bool operator!=(const TVec& b) const {
//        for (unsigned i=0;i<N;i++)
//            if ( std::fabs( (double)(data[i] - b.data[i]) ) > EQUALITY_THRESHOLD ) return true;
//        return false;
//    }
//    inline bool operator < (const TVec& v ) const {
//        for( unsigned i=0; i<N; i++ ){
//            if( data[i]<v.data[i] )
//                return true;  // (*this)<v
//            else if( data[i]>v.data[i] )
//                return false; // (*this)>v
//        }
//        return false; // (*this)==v
//    }

//    T data[N];
//};

//class DrawBBox {
//public:

//    DrawBBox() {
//      minBBox = Eigen::Vector3d(std::numeric_limits<double>::max(),std::numeric_limits<double>::max(),std::numeric_limits<double>::max());
//      maxBBox = Eigen::Vector3d(std::numeric_limits<double>::min(),std::numeric_limits<double>::min(),std::numeric_limits<double>::min());
//    }

//    void include(const DrawBBox & bbox) {
//      include(bbox.minBBox);
//      include(bbox.maxBBox);
//    }

//    void include(const Eigen::Vector3d & p) {
//      include(p.data());
//    }

//    void include(const TVec<double,3> & p) {
//      include(p.data);
//    }

//    const Eigen::Vector3d & getMinBBox () { return minBBox; }

//    const Eigen::Vector3d & getMaxBBox () { return maxBBox; }

//private:

//    void include(const double * p) {
//      if (p[0]<minBBox[0]) minBBox[0] = p[0];
//      if (p[1]<minBBox[1]) minBBox[1] = p[1];
//      if (p[2]<minBBox[2]) minBBox[2] = p[2];

//      if (p[0]>maxBBox[0]) maxBBox[0] = p[0];
//      if (p[1]>maxBBox[1]) maxBBox[1] = p[1];
//      if (p[2]>maxBBox[2]) maxBBox[2] = p[2];
//    }

//    Eigen::Vector3d minBBox;
//    Eigen::Vector3d maxBBox;
//};

//class BaseMesh {
//public:

//  typedef TVec<double,3> TVec3;
//  typedef TVec<double,2> TTexCoord;
//  typedef TVec<int,3> TTriangle;

//  static std::shared_ptr<BaseMesh> load(const std::filesystem::path & path);

//  virtual DrawBBox bbox() { return m_bbox; }

//  void draw();

//protected:

//  virtual bool loadFilename(const std::string & filename) = 0;

//  void addPoint(const TVec3 & p) {
//    m_points.push_back(p);
//    m_bbox.include(p);
//  }

////  void addTriangle(const TTriangle & t) {
////    m_triangles.push_back(t);
////  }

////  void addTexture(const TTexCoord & t) {
////    m_textures.push_back(t);
////  }

//  std::vector<TVec3> m_points;
//  std::vector<TTriangle> m_triangles;
//  std::vector<TTexCoord> m_textures;

//  DrawBBox m_bbox;

//};

//}
