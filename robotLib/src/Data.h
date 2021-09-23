#pragma once

#include <string>
#include <iostream>

namespace robot {

class BaseRobot;

class BaseData {
public:

    virtual void read(std::string val) = 0;

    void addData(BaseRobot * r, std::string name);
};

template<class T>
class Data : public BaseData {
public:
    Data(BaseRobot * r, std::string name, T val);

    void read(std::string val) {
        std::cout << "Unable to read parameter" << std::endl;
    }

    inline const T & getValue() {
        return m_val;
    }

private:
    T m_val;
};

//template<>
//void Data<double>::read(std::string val) {
//    val=1.0;
//}

}
