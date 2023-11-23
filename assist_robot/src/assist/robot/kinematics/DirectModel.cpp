#include <assist/robot/kinematics/DirectModel.h>
#include <assist/core/ObjectFactory.h>

namespace assist::robot::kinematics {

int DirectModelClass = core::RegisterObject("DirectModel")
.add_task<DirectModel>();

}
