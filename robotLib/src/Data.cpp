#include <Data.h>
#include <RobotModel.h>

namespace robot {

void BaseData::addData(BaseRobot * r, std::string name) {
    r->addData(name, this);
}

//template<>
//void Data<double>::read(std::string val) {
//    std::cout << "READ DOUBLE" << std::endl;
//}


}
