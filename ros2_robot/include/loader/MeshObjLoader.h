#pragma once

#include <vector>
#include <iostream>
#include <math.h>

#define EQUALITY_THRESHOLD 1e-6

namespace robot {

class MeshObjLoader {
public:
//    typedef double TVec3[3];
//    typedef double TTexCoord[2];
//    typedef int TTriangle[3];

    template<class T, int N>
    struct TVec {
        T & operator[](int i) { return data[i]; }
        bool operator!=(const TVec& b) const {
            for (unsigned i=0;i<N;i++)
                if ( std::fabs( (double)(data[i] - b.data[i]) ) > EQUALITY_THRESHOLD ) return true;
            return false;
        }
        inline bool operator < (const TVec& v ) const {
            for( unsigned i=0; i<N; i++ ){
                if( data[i]<v.data[i] )
                    return true;  // (*this)<v
                else if( data[i]>v.data[i] )
                    return false; // (*this)>v
            }
            return false; // (*this)==v
        }
        T data[N];
    };

    typedef TVec<double,3> TVec3;
    typedef TVec<double,2> TTexCoord;
    typedef TVec<int,3> TTriangle;

    void load(const char * filename);

private:

    bool read_obj(std::ifstream & in);

    std::vector<TVec3> m_points;
    std::vector<TTriangle> m_triangles;
    std::vector<TTexCoord> m_textures;

};

}
