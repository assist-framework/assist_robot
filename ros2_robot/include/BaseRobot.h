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

namespace robot {

using namespace std::chrono_literals;

struct DrawBBox {
    Eigen::Vector3d minBBox;
    Eigen::Vector3d maxBBox;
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

//    callback_handle_ = this->add_on_set_parameters_callback(
//    [=] (const std::vector<rclcpp::Parameter> &parameters) -> rcl_interfaces::msg::SetParametersResult{
//        rcl_interfaces::msg::SetParametersResult result;
//        result.successful = true;
//        result.reason     = "success";

//        for (const auto &param : parameters) {
//          std::cout << param.get_name() << std::endl;
//        }

//        std::string interpolation;
//        this->get_parameter("jointInterpolator", interpolation);
//        createInterpolator(interpolation);

//        std::cout << "CALLBACK " << std::endl;
//        return result;
//    });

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

      Eigen::VectorXd joint = inverseModel(pos,ori);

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

    Gui::openGui(this);
  }

  virtual Eigen::VectorXd inverseModel(const Eigen::Vector3d & pos, const Eigen::Quaterniond & rot) = 0;

  virtual Eigen::VectorXd getJoint() = 0;

  virtual Eigen::Vector3d getPosition() = 0;

  virtual Eigen::Quaterniond getOrientation() = 0;

  virtual DrawBBox drawBBox() {
      DrawBBox bbox;
      bbox.minBBox=Eigen::Vector3d();
      bbox.maxBBox=Eigen::Vector3d();
      return bbox;
  }

  virtual void draw() {}

private:
  virtual void moveJoint(const Eigen::VectorXd & joint) = 0;

  void publish() {
    std_msgs::msg::Float64MultiArray msgJoint;

    Eigen::VectorXd joint = getJoint();

    msgJoint.data.resize(joint.size());
    for (unsigned i=0;i<joint.size();i++) msgJoint.data[i] = joint[i];

    Eigen::Vector3d pos = getPosition();
    Eigen::Quaterniond quat = getOrientation();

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

  std::shared_ptr<BaseJointInterpolator> m_interpolator;
};

}
