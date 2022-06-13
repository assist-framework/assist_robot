#pragma once

#include <ros2/flow/BaseObject.h>
#include <ros2/flow/data/DataFileName.h>

namespace ros2::robot::gl {
/*!
 * \class OpenCVBlobTracker
 * \brief tracks blobs depending on tracked feature
 */
class URDFLoader : public flow::BaseObject {
public:

    Data<flow::Filename> d_filename;

    URDFLoader()
    : d_filename(initData(&d_filename , "filename",  "File path to urdf")) {}

};

}
