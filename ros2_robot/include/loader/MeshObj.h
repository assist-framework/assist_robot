#pragma once

#include <BaseMesh.h>

namespace robot {

class MeshObj : public BaseMesh {
public:
//    typedef double TVec3[3];
//    typedef double TTexCoord[2];
//    typedef int TTriangle[3];

    bool loadFilename(const std::string & filename) override ;

private:

    bool read_obj(std::ifstream & in);

};

}
