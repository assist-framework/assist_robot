#include <Data.h>
#include <BaseRobot.h>

namespace robot {

void BaseData::addData(BaseRobot * r, std::string name) {
    r->addData(name, this);
}

template<class T>
Data<T>::Data(BaseRobot * r, std::string name, T val)
: m_val(val) {
    addData(r, name);
}

}
