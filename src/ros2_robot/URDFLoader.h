#pragma once

#include <sofa/core/objectmodel/BaseObject.h>
#include <sofa/core/objectmodel/DataFileName.h>

namespace sofa::ros2_robot {
/*!
 * \class OpenCVBlobTracker
 * \brief tracks blobs depending on tracked feature
 */
class URDFLoader : public sofa::core::objectmodel::BaseObject {
public:

    SOFA_CLASS (URDFLoader, sofa::core::objectmodel::BaseObject) ;

    sofa::core::objectmodel::DataFileName d_filename;

    URDFLoader()
    : d_filename(initData(&d_filename , "filename",  "File path to urdf")) {}

};

}
