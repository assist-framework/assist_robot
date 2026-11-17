#include <assist/robot/RobotModel.h>
#include <assist/robot/ToolBox.h>
#include <assist/core/model/Base.h>
#include <assist/core/model/links/DataLinks.h>
#include <assist/core/ObjectFactory.h>
#include <assist/core/factory/TypeConvFactory.h>

namespace assist::robot {

int DataRobotClass = assist::core::ObjectFactory::RegisterData()
.add<RobotJoints>(R"(* The `RobotJoints` class is a specialized container for representing a
     * robot's joint configuration, inheriting from `Eigen::VectorXd`. It provides
     * convenient initialization from an Eigen vector, as well as input/output
     * streaming operators for reading from and writing to text streams. This allows
     * joint configurations to be easily serialized, deserialized, and used within
     * numerical computations and robotic control algorithms.)")
.add<transform::RobotTransform>(R"(* The `RobotTransform` class represents a 4x4 homogeneous transformation matrix,
     * used for encoding both rotation and translation in 3D space. It provides
     * constructors from another matrix or a `Rigid3d` pose, and supports operations
     * such as multiplication with `Rigid3d` objects, inverse transformations, and
     * application of additional transformations. The class also allows setting and
     * retrieving position, orientation, and scale components, transforming points,
     * and streaming the matrix to and from text streams. This is essential for
     * robotic kinematics, coordinate frame conversions, and spatial computations.)");

int conv = assist::core::TypeConvFactory::RegisterConversion("")
.add<transform::RobotTransform, Mat4x4d>([](const transform::RobotTransform* source, Mat4x4d* destination) {
    *destination = static_cast<const Mat4x4d&>(*source);
})
.add<Mat4x4d, transform::RobotTransform>([](const Mat4x4d* source, transform::RobotTransform* destination) {
    *destination = transform::RobotTransform(*source);
})
.add<std::vector<double>,RobotJoints>([](const std::vector<double> *res,RobotJoints *data){
    //the joint order in ur_driver is strange
    data->resize(res->size());
    if(res->size()>1)
    {
        (*data)[0] = (*res)[res->size()-1];
        for (unsigned i=1; i< res->size(); i++){
            (*data)[i] = (*res)[i-1];
        }
    }})

.add<RobotJoints,std::vector<double>>([](const RobotJoints *res, std::vector<double> *data){

    data->resize(res->size());

    for (unsigned i=0; i< res->size(); i++)
    {
        (*data)[i] = (*res)[i];
    }
});


}

