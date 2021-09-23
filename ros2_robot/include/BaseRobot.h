#pragma once

#include <chrono>
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <Eigen/SVD>
#include <BaseJointInterpolator.h>
#include <Gui.h>
#include <BaseMesh.h>
#include <string>
#include <iostream>
#include <filesystem>

namespace robot {

using namespace std::chrono_literals;

struct Rigid {
    Eigen::Vector3d center;
    Eigen::Quaterniond orientation;

    Rigid(const Eigen::Vector3d & c, const Eigen::Quaterniond & o) : center(c), orientation(o) {}

    void operator*=(const Rigid & R) {
        Eigen::Matrix4d T1 = this->transform();
        Eigen::Matrix4d T2 = R.transform();

        Eigen::Matrix4d T3=T1*T2;

        Eigen::Matrix3d M;
        for (unsigned j=0;j<3;j++) {
            center(j)=T3(j,3);
            for (unsigned i=0;i<3;i++)
                M(j,i) = T3(j,i);
        }
        orientation=Eigen::Quaterniond(M);
    }

    Eigen::Matrix4d transform() const {
        Eigen::Matrix4d res;
        Eigen::Matrix3d M = orientation.toRotationMatrix();
        for (unsigned j=0;j<3;j++) {
            res(j,3)=center(j);
            for (unsigned i=0;i<3;i++)
                res(j,i) = M(j,i);
        }
        res(3,3)=1;
        return res;
    }

    void writeOpenGlMatrix(double * res) const {
      Eigen::Matrix3d M = orientation.toRotationMatrix();
      for (unsigned j=0;j<3;j++) {
          res[3*4+j]=center(j);
          res[j*4+3]=0;
          for (unsigned i=0;i<3;i++)
              res[i*4+j] = M(j,i);
      }
      res[3*4+3]=1;
    }

};

class BaseRobot : public rclcpp::Node {
public:
  friend class BaseJointInterpolator;

  rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr m_target_pose_sub;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr m_target_joints_sub;

  rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr m_robot_pose_pub;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr m_robot_joints_pub;

  rclcpp::TimerBase::SharedPtr m_update_timer;
  OnSetParametersCallbackHandle::SharedPtr callback_handle_;

  BaseRobot(const rclcpp::NodeOptions &options) : Node("mrv1a_driver", options) {

    this->declare_parameter<std::string>("jointInterpolator", "DefaultJointInterpolator");
    this->declare_parameter<int>("maxIt", 100);
    this->declare_parameter<double>("dx", 0.001);
    this->declare_parameter<double>("epsilon", 0.001);
    this->declare_parameter<double>("rotationError", 0.0001);

    m_actualJoints.resize(6);
    for (unsigned i=0;i<m_actualJoints.size();i++) m_actualJoints[i]=0.0;

    std::string interpolation;
    this->get_parameter("jointInterpolator", interpolation);
    createInterpolator(interpolation);

    m_target_pose_sub = this->create_subscription<geometry_msgs::msg::Pose>(rclcpp::expand_topic_or_service_name("input/pos", get_name(), get_namespace()), 1,
    [=](const geometry_msgs::msg::Pose::SharedPtr msg) {
      Eigen::Vector3d pos(msg->position.x,msg->position.y,msg->position.z);

      Eigen::Quaterniond ori;
      ori.x()=msg->orientation.x;
      ori.y()=msg->orientation.y;
      ori.z()=msg->orientation.z;
      ori.w()=msg->orientation.w;

      Eigen::VectorXd joint; // = inverseModel(pos,ori);

      moveJoint(joint);
    });

    m_target_joints_sub = this->create_subscription<std_msgs::msg::Float64MultiArray>(rclcpp::expand_topic_or_service_name("input/joints", get_name(), get_namespace()), 1,
    [=](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
      Eigen::VectorXd joint;
      joint.resize(msg->data.size());

      for (unsigned i=0;i<msg->data.size();i++) joint[i] = msg->data[i];

      moveJoint(joint);
    });

    m_robot_pose_pub   = this->create_publisher<geometry_msgs::msg::Pose>(rclcpp::expand_topic_or_service_name("output/pose", get_name(), get_namespace()), 1);
    m_robot_joints_pub = this->create_publisher<std_msgs::msg::Float64MultiArray>(rclcpp::expand_topic_or_service_name("output/joints", get_name(), get_namespace()), 1);

    m_update_timer = create_wall_timer(30ms, [=]() { publish(); });

    std::string path = "/home/hadrien/travail/ros2_robot/mrv1a/obj/";

    //To Sort filenames
    std::set<std::filesystem::path> sorted_by_name;
    for (auto &entry : std::filesystem::directory_iterator(path))
      sorted_by_name.insert(entry.path());

    for (const auto & entry : sorted_by_name) {
        std::cout << entry << std::endl;
        std::shared_ptr<BaseMesh> mesh = BaseMesh::load(entry);
        if (mesh != NULL) m_meshes.push_back(mesh);
    }


    Gui::openGui(this);
  }

  DrawBBox getDrawBBox() {
    DrawBBox bbox;
    for (unsigned i=0;i<m_meshes.size();i++) bbox.include(m_meshes[i]->bbox());
    return bbox;
  }

  void draw();

//  virtual unsigned getNbJoints() = 0;

  virtual double getTheta(unsigned i) = 0;

  virtual double getOffset(unsigned i) = 0;

  virtual double getLength(unsigned i) = 0;

  virtual double getAlpha(unsigned i) = 0;

  virtual double getMinValues(unsigned i) = 0;

  virtual double getMaxValues(unsigned i) = 0;

protected:
  virtual void moveJoint(const Eigen::VectorXd & joint) = 0;

  void publish() {
    std_msgs::msg::Float64MultiArray msgJoint;

    Eigen::VectorXd & joint = m_actualJoints;

    msgJoint.data.resize(joint.size());
    for (unsigned i=0;i<joint.size();i++) msgJoint.data[i] = joint[i];

    Rigid eefector = directModel(joint);

    Eigen::Vector3d pos = eefector.center;
    Eigen::Quaterniond quat = eefector.orientation;

    geometry_msgs::msg::Pose msgPos;
    msgPos.position.x=pos[0];
    msgPos.position.y=pos[1];
    msgPos.position.z=pos[2];

    msgPos.orientation.x=quat.x();
    msgPos.orientation.y=quat.y();
    msgPos.orientation.z=quat.z();
    msgPos.orientation.w=quat.w();

    m_robot_pose_pub->publish(msgPos);
    m_robot_joints_pub->publish(msgJoint);
  }

  void createInterpolator(std::string name) {
    m_interpolator=BaseJointInterpolator::create_factory(name);
    m_interpolator->setRobot(this);
    m_interpolator->createParameters();
  }

  Rigid directModel(Eigen::VectorXd q) {
      Rigid T = Rigid(Eigen::Vector3d(), Eigen::Quaterniond());
      for (int i = 0; i < q.size(); i++) T *= getLinkTransformation(i, q[i]);
      return T;
  }

  Rigid getLinkTransformation(int index, double q) {
      double ct = cos((q + getTheta(index)));
      double st = sin((q + getTheta(index)));
      double ca = cos(getAlpha(index));
      double sa = sin(getAlpha(index));
      double d  = getOffset(index);
      double a  = getLength(index);

      Eigen::Matrix3d M;
      M(0,0) = ct;
      M(0,1) = -st * ca;
      M(0,2) = st * sa;

      M(1,0) = st;
      M(1,1) = ct * ca;
      M(1,2) = -ct * sa;

      M(2,0) = 0;
      M(2,1) = sa;
      M(2,2) = ca;

      Eigen::Vector3d position;
      position[0] = a * ct;
      position[1] = a * st;
      position[2] = d;

      return Rigid(position,Eigen::Quaterniond(M));
  }


  std::shared_ptr<BaseJointInterpolator> m_interpolator;
  std::vector<std::shared_ptr<BaseMesh> > m_meshes;
  Eigen::VectorXd m_actualJoints;
};

}
