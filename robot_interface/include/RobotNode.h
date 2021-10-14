#pragma once

#include <chrono>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <iostream>
#include <filesystem>
#include <RobotInterface.h>
#include <robot_msgs/srv/robot_model.hpp>

namespace robot {

using namespace std::chrono_literals;

class Publisher {
public:
  virtual void publish() = 0;
};

class RobotNode : public rclcpp::Node {
public:
    rclcpp::Service<robot_msgs::srv::RobotModel>::SharedPtr s_robot_model;

    RobotNode(const char * name, const Model * m, const rclcpp::NodeOptions &options)
    : Node(name,options)
    , m_model(m) {

        this->declare_parameter<int>("maxIt", 100);
        this->declare_parameter<double>("dx", 0.001);
        this->declare_parameter<double>("epsilon", 0.001);
        this->declare_parameter<double>("rotationError", 0.0001);

        std::string service_model = get_name() + std::string("/model");//rclcpp::expand_topic_or_service_name("input/joints", get_name(), get_namespace())
//                                    rclcpp::expand_topic_or_service_name("/model", get_name(), get_namespace());

        s_robot_model = this->create_service<robot_msgs::srv::RobotModel>(service_model.c_str(),std::bind(&RobotNode::sendModel,this,std::placeholders::_1,std::placeholders::_2));

        m_update_timer = create_wall_timer(30ms,std::bind(&RobotNode::timer_publish,this));


//        this->declare_parameter("positionBase");
//        this->set_parameters({rclcpp::Parameter("positionBase", std::vector<double>({0, 0, 0, 0, 0, 0, 1}))});

//        this->declare_parameter<double>("scale", 1);
    }

//    double getScale() {
//        double scale = 1.0;
//        this->get_parameter("scale", scale);
//        return scale;
//    }

    Rigid getPositionBase() {
        rclcpp::Parameter param;
        this->get_parameter("positionBase", param);
        std::vector<double> data = param.as_double_array();
        if (data.size() != 7) {
            std::cerr << "Error cannot read parameter positionBase " << std::endl;
            return Rigid();
        }

        return Rigid(Eigen::Vector3d(data[0],data[1],data[2]),
                     Eigen::Quaterniond(data[3],data[4],data[5],data[6]));
    }

    unsigned getSize() {
      return m_model->getSize();
    }

    const Model * getModel() {
      return m_model;
    }

    void addPublisher(Publisher * p) { m_publishers.push_back(p); }


    RobotInterface::Joint validateJoints(const RobotInterface::Joint & angles) {
      RobotInterface::Joint validatedJoints;
      validatedJoints.resize(m_model->getSize());
      // Unwrap resulting angles

      if (angles.size() != m_model->getSize()) {
          std::cerr << "ERROR reveied a joint command with incorrect size" << std::endl;
          return validatedJoints;
      }

      for (unsigned i = 0; i < angles.size(); i++) {
          if (angles[i]<m_model->getMinValues(i)) validatedJoints[i] = m_model->getMinValues(i);
          else if (angles[i]>m_model->getMaxValues(i)) validatedJoints[i] = m_model->getMaxValues(i);
          else validatedJoints[i] = angles[i];
      }

      return validatedJoints;
    }

private:
    const Model * m_model;
    std::vector<Publisher*> m_publishers;
    rclcpp::TimerBase::SharedPtr m_update_timer;

    void timer_publish() {
      for (unsigned i=0;i<m_publishers.size();i++)
        m_publishers[i]->publish();
    }

    void sendModel(const std::shared_ptr<robot_msgs::srv::RobotModel::Request> /*request*/, std::shared_ptr<robot_msgs::srv::RobotModel::Response> msgModel) {
      msgModel->modified=m_model->isModified();
      for (unsigned i=0;i<m_model->getSize();i++) {
          msgModel->theta.push_back(m_model->getTheta(i));
          msgModel->alpha.push_back(m_model->getAlpha(i));
          msgModel->offset.push_back(m_model->getOffset(i));
          msgModel->length.push_back(m_model->getLength(i));
      }

      for (unsigned i=0;i<=m_model->getSize();i++) {
          robot_msgs::msg::RobotMesh msgMesh;

          ModelMesh mesh = m_model->getMesh(i);

          for (unsigned j=0;j<mesh.getNpositions();j++) {
              msgMesh.position.push_back(mesh.getPosition(j));
          }

          for (unsigned j=0;j<mesh.getNtriangles();j++) {
              msgMesh.triangles.push_back(mesh.getTriangle(j));
          }

          msgModel->meshes.push_back(msgMesh);
      }
    }
};

}
