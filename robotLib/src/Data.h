#pragma once

#include <string>
#include <iostream>
#include <vector>
#include <sstream>
#include <BaseMesh.h>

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

    Data(BaseRobot * r, std::string name)
    : m_val(T()) {
        addData(r, name);
    }


    Data(BaseRobot * r, std::string name, T val)
    : m_val(val) {
        addData(r, name);
    }

    void read(std::string val) {
        std::istringstream stm(val) ;
        stm >> m_val;
//        std::cout << "Unable to read data " << typeid(this).name() << std::endl;
    }

    inline const T & getValue() {
        return m_val;
    }

private:
    T m_val;
};

//template<>
//inline void Data<double>::read(std::string val) {
//   std::cout << "READ DOUBLE" << std::endl;
//}

//template<>
//inline void Data<int>::read(std::string val) {
//    std::cout << "READ INT" << std::endl;
//}

//template<>
//inline void Data<unsigned>::read(std::string val) {
//    std::cout << "READ UNSIGNED" << std::endl;
//}

template<>
inline void Data<std::vector<double> >::read(std::string val) {
    std::istringstream stm(val) ;
    double value;
    while( stm >> value ) m_val.push_back(value) ;
}

template<>
inline void Data<DrawBBox>::read(std::string val) {
    std::istringstream stm(val) ;
    stm >> m_val.getMinBBox()[0];
    stm >> m_val.getMinBBox()[1];
    stm >> m_val.getMinBBox()[2];

    stm >> m_val.getMaxBBox()[0];
    stm >> m_val.getMaxBBox()[1];
    stm >> m_val.getMaxBBox()[2];
}


template<>
inline void Data<std::string>::read(std::string val) {
    m_val = val;
}

}
