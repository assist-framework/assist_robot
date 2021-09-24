#pragma once

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <Eigen/SVD>
#include <functional>
#include <string>
#include <map>
#include <memory>
#include <iostream>

namespace robot {

#define DECLARE_CLASS(CLASS_NAME) \
bool declare_init##CLASS_NAME = BaseJointInterpolator::registerFactory<CLASS_NAME>(#CLASS_NAME);

class BaseRobot;

class BaseJointInterpolator {
public:
  typedef std::function< std::shared_ptr<BaseJointInterpolator>() > CreateFunction;

  virtual void setTarget(Eigen::VectorXd ) = 0;

  static std::shared_ptr<BaseJointInterpolator> create_factory(rclcpp::Node * node, std::string name) {
    auto it = getFactory().find(name);
    if (it != getFactory().end()) return it->second();
    std::cerr << "Error cannot find interpolator with name " << name << " create a default one" << std::endl;
    return createDefault();
  }

  void setRobot(BaseRobot * r) {
    m_robot = r;
  }

  template<class T>
  static int registerFactory(std::string name) {
    getFactory()[name] = std::bind(&BaseJointInterpolator::create<T>);
    return getFactory().size();
  }

  virtual void createParameters() = 0;

protected:
  void moveRobot(Eigen::VectorXd );

//  template<class T>
//  void declare_parameter(std::string name, T defaultValue) {
//    this->m_robot->declare_parameter<T>(name, value);
//  }

  BaseRobot * m_robot;

private:
  static std::map<std::string, CreateFunction > & getFactory() {
    static std::map<std::string, CreateFunction > * s_factory = NULL;
    if (s_factory == NULL) s_factory = new std::map<std::string, CreateFunction >();
    return *s_factory;
  }

  template<class T>
  static std::shared_ptr<BaseJointInterpolator> create() {
    return std::shared_ptr<BaseJointInterpolator>(new T());
  }

  static std::shared_ptr<BaseJointInterpolator> createDefault();
};

}
