#pragma once

#include <chrono>
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <string>
#include <iostream>
#include <filesystem>
#include <Rigid.h>
#include <ros2_robot_msgs/srv/robot_model.hpp>

namespace robot {

using namespace std::chrono_literals;

template<class MODEL>
class RobotNode : public rclcpp::Node {
public:
  typedef typename Eigen::Matrix<double, MODEL::size, 1> Joint;

  rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr r_target_pose_sub;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr r_target_joints_sub;

  rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr p_robot_pose_pub;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr p_robot_joints_pub;

  rclcpp::Service<ros2_robot_msgs::srv::RobotModel>::SharedPtr s_robot_model;


//  OnSetParametersCallbackHandle::SharedPtr callback_handle_;

  RobotNode(const char * name, const rclcpp::NodeOptions &options) : Node(name,options) {
    this->declare_parameter<int>("maxIt", 100);
    this->declare_parameter<double>("dx", 0.001);
    this->declare_parameter<double>("epsilon", 0.001);
    this->declare_parameter<double>("rotationError", 0.0001);

    std::string topic_input_pos = get_name() + std::string("___input_pos");//rclcpp::expand_topic_or_service_name("input/pos", get_name(), get_namespace())
    std::string topic_input_joint = get_name() + std::string("___input_joint");//rclcpp::expand_topic_or_service_name("input/joints", get_name(), get_namespace())

    std::string topic_output_pos = get_name() + std::string("___output_pos");//rclcpp::expand_topic_or_service_name("input/joints", get_name(), get_namespace())
    std::string topic_output_joint = get_name() + std::string("___output_joint");//rclcpp::expand_topic_or_service_name("input/joints", get_name(), get_namespace())

    std::string service_model = get_name() + std::string("___model");//rclcpp::expand_topic_or_service_name("input/joints", get_name(), get_namespace())

    r_target_pose_sub = this->create_subscription<geometry_msgs::msg::Pose>(topic_input_pos.c_str(), 1,
    [=](const geometry_msgs::msg::Pose::SharedPtr msg) {
      Eigen::Vector3d pos(msg->position.x,msg->position.y,msg->position.z);

      Eigen::Quaterniond ori;
      ori.x()=msg->orientation.x;
      ori.y()=msg->orientation.y;
      ori.z()=msg->orientation.z;
      ori.w()=msg->orientation.w;

      movePosition(pos,ori);
    });

    r_target_joints_sub = this->create_subscription<std_msgs::msg::Float64MultiArray>(topic_input_joint.c_str(), 1,
    [=](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
      Joint joint;
      for (unsigned i=0;i<msg->data.size();i++) joint[i] = msg->data[i];
      moveJoint(wrapAngles(joint));
//      moveJoint(joint);
    });

    p_robot_pose_pub   = this->create_publisher<geometry_msgs::msg::Pose>(topic_output_pos.c_str(), 1);
    p_robot_joints_pub = this->create_publisher<std_msgs::msg::Float64MultiArray>(topic_output_joint.c_str(), 1);

    s_robot_model = this->create_service<ros2_robot_msgs::srv::RobotModel>(service_model.c_str(),
    [=](const std::shared_ptr<ros2_robot_msgs::srv::RobotModel::Request> /*request*/, std::shared_ptr<ros2_robot_msgs::srv::RobotModel::Response> msgModel) {
       for (unsigned i=0;i<MODEL::size;i++) {
           msgModel->theta.push_back(MODEL::Theta[i]);
           msgModel->alpha.push_back(MODEL::Alpha[i]);
           msgModel->offset.push_back(MODEL::Offset[i]);
           msgModel->length.push_back(MODEL::Length[i]);
       }

       for (unsigned i=0;i<MODEL::nmesh;i++) {
           ros2_robot_msgs::msg::RobotMesh msgMesh;

           for (unsigned j=0;j<MODEL::n_positions[i];j++) {
               msgMesh.position.push_back(MODEL::positions[i][j]);
           }

           for (unsigned j=0;j<MODEL::n_triangles[i];j++) {
               msgMesh.triangles.push_back(MODEL::triangles[i][j]);
           }

           msgModel->meshes.push_back(msgMesh);
       }
    });

    m_update_timer = create_wall_timer(30ms, [=]() {
        std_msgs::msg::Float64MultiArray msgJoint;

        const Joint & joint = getJoint();

        msgJoint.data.resize(joint.size());
        for (unsigned i=0;i<joint.size();i++) msgJoint.data[i] = joint[i];

        Rigid eefector = getPosition();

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

        p_robot_pose_pub->publish(msgPos);
        p_robot_joints_pub->publish(msgJoint);
    });
  }

  void init() {
    moveJoint(wrapAngles(getJoint()));
  }


  virtual void movePosition(const Eigen::Vector3d& targetPosition, const Eigen::Quaterniond& targetOrientation) = 0;

  virtual void moveJoint(const Joint & joint) = 0;

  virtual const Joint & getJoint() = 0;

  virtual Rigid getPosition() {
      return directModel(getJoint());
  }

protected:
  Rigid directModel(const Joint & q) {
      Rigid T = Rigid(Eigen::Vector3d(0,0,0), Eigen::Quaterniond(1,0,0,0));
      for (unsigned i = 0; i < q.size(); i++) T *= Rigid::getLinkTransformation(MODEL::Theta[i],
                                                                                MODEL::Alpha[i],
                                                                                MODEL::Offset[i],
                                                                                MODEL::Length[i],
                                                                                q[i]);
      return T;
  }

  Joint iterativeInverseModel(const Eigen::Vector3d& targetPosition, const Eigen::Quaterniond& targetOrientation, Joint q, const std::vector<bool> & targetDof, const std::vector<bool> & totalDof) {
      unsigned it     = 0;
      double tr_error = 0.0;
      double rotError = 0.0;

      Eigen::Quaterniond invTargetOrientation = targetOrientation.inverse();

      unsigned maxIt = 100;
      this->get_parameter("maxIteration", maxIt);

      double translationError = 0.001;
      this->get_parameter("epsilon", translationError);

      double rotationError = 0.0001;
      this->get_parameter("rotationError", rotationError);

      while (it < maxIt) {
          Rigid eeRigid = directModel(q);
          Eigen::Vector3d eePosition = eeRigid.center;
          Eigen::Quaterniond eeOrientation = eeRigid.orientation;

          // Error calculations:
          Eigen::Vector3d trError = targetPosition - eePosition;
          tr_error      = trError.norm();
          // tr_error= computeTranslationError(trError, targetDof);
          Eigen::Quaterniond rot_error = eeOrientation * invTargetOrientation;
          rotError       = computeRotationError(rot_error, targetDof);

          if (tr_error < translationError && rotError < rotationError) return q;

          // Jacobian Computation:
          Eigen::MatrixXd J    = jacobian(q, eePosition, eeOrientation, targetDof, totalDof);
          Eigen::MatrixXd invJ = pinv(J);

          // Problem Resolution
          Eigen::VectorXd Fx  = eigenVector(trError, rot_error, targetDof);
          Eigen::VectorXd mdq = invJ * Fx;  // mdq = -dq

          int disp = 0;
          for (int i = 0; i < q.size(); ++i) {
              if (totalDof[i]) {
                  q[i] -= mdq(disp++);
              }
          }
          it++;
      }
      // q = old_q;
      std::cerr << "No convergence after " << it << " of iterations of inverse model, TranslationError = " << tr_error << "   rot Error = " << rotError << std::endl;

      return q;
  }


private:



  Joint wrapAngles(const Joint & angles) {
      Joint wrappedAngles = angles;
      // Unwrap resulting angles
      for (unsigned i = 0; i < angles.size(); i++) {
          if (angles[i]<MODEL::MinValues[i]) wrappedAngles[i] = MODEL::MinValues[i];
          else if (angles[i]>MODEL::MaxValues[i]) wrappedAngles[i] = MODEL::MaxValues[i];
          else wrappedAngles[i] = angles[i];

//          if (wrappedAngles[i] > 0)
//              wrappedAngles[i] = fmod(wrappedAngles[i], 2 * M_PI);
//          else
//              wrappedAngles[i] = -fmod(-wrappedAngles[i], 2 * M_PI);
//          if (wrappedAngles[i] > M_PI)
//              wrappedAngles[i] -= 2 * M_PI;
//          else if (wrappedAngles[i] < -M_PI) {
//              wrappedAngles[i] += 2 * M_PI;
//          }


      }
      return wrappedAngles;
  }



  /**
   * Finite differences Jacobian computation
   * @return Jacobian Matrix dx/dq
   */
  Eigen::MatrixXd jacobian(const Joint & q, const Eigen::Vector3d& eePosition, const Eigen::Quaterniond & eeOrientation, const std::vector<bool>& targetDof, const std::vector<bool>& totalDof) {
      int JLin = 0, JCol = 0;

      for (int i = 0; i < q.size(); ++i) {
          if (targetDof[i]) ++JLin;
          if (totalDof[i]) ++JCol;
      }
      Eigen::MatrixXd J(JLin, JCol);

      // End Effector
      Joint q2;
      q2.resize(q.size());
      for (int i = 0; i < q.size(); i++) q2[i] = q[i];

      double dx = 0.001;
      this->get_parameter("dx", dx);

      // Loop to implement next column of J
      int j0 = 0;
      for (int j = 0; j < q.size(); ++j) {
          if (totalDof[j]) {
              q2[j] += dx;
              Rigid eeRigid = directModel(q2);
              Eigen::Vector3d ee_pos  = eeRigid.center;
              Eigen::Quaterniond ee_Quat = eeRigid.orientation;

              Eigen::Vector3d trans_error = eePosition - ee_pos;
              Eigen::Quaterniond rot_error = ee_Quat * eeOrientation.inverse();

              Eigen::VectorXd jline = eigenVector(trans_error, rot_error, targetDof);

              for (int i = 0; i < JLin; ++i) {
                  J(i, j0) = jline(i) / dx;
              }

              q2[j] = q[j];
              ++j0;
          }
      }
      return J;
  }

  double computeTranslationError(const Eigen::Vector3d& v, const std::vector<bool>& targetDof) {
      double t = 0.0;
      if (targetDof[0]) t += v[0] * v[0];
      if (targetDof[1]) t += v[1] * v[1];
      if (targetDof[2]) t += v[2] * v[2];
      return t;
  }

  double computeRotationError(const Eigen::Quaterniond& R, const std::vector<bool>& targetDof) {
      Eigen::Vector3d euler = toEulerVector(R);

      double d0 = (targetDof[3]) ? cos(euler[0]) : 1.0;
      double d1 = (targetDof[4]) ? cos(euler[1]) : 1.0;
      double d2 = (targetDof[5]) ? cos(euler[2]) : 1.0;

      double a = 0.5 * (d0 + d1 + d2 - 1);

      if (a > 1.0)
          a = 1.0;
      else if (a < -1.0)
          a = -1.0;

      return acos(a);
  }

  Eigen::VectorXd eigenVector(const Eigen::Vector3d& T, const Eigen::Quaterniond & R, const std::vector<bool>& targetDof) {
      int JLin = 0;
      for (unsigned i = 0; i < targetDof.size(); ++i) {
          if (targetDof[i]) JLin++;
      }

      Eigen::VectorXd Fx(JLin);

      int i0 = 0;
      if (targetDof[0]) Fx(i0++) = T[0];
      if (targetDof[1]) Fx(i0++) = T[1];
      if (targetDof[2]) Fx(i0++) = T[2];

      Eigen::Vector3d euler = toEulerVector(R);

      if (targetDof[3]) Fx(i0++) = euler[0];
      if (targetDof[4]) Fx(i0++) = euler[1];
      if (targetDof[5]) Fx(i0++) = euler[2];

      return Fx;
  }

  Eigen::Vector3d toEulerVector(const Eigen::Quaterniond & Q) {
      Eigen::Quaterniond q = Q;
      q.normalize();

      // Cancel numerical drifting by clamping on [-1 ; 1]
      double y = std::max(double(-1.0), std::min(double(1.0), double(2.)*(q.w()*q.y() - q.z()*q.x())));

      Eigen::Vector3d vEuler;
      vEuler[0] = atan2(2*(q.w()*q.x() + q.y()*q.z()) , (1-2*(q.x()*q.x() + q.y()*q.y())));   //roll
      vEuler[1] = asin(y); // pitch
      vEuler[2] = atan2(2*(q.w()*q.z() + q.x()*q.y()) , (1-2*(q.y()*q.y() + q.z()*q.z())));   //yaw
      return vEuler;
  }

  Eigen::MatrixXd pinv(const Eigen::MatrixXd& J) {
      size_t non_redundant_dofs = std::min(J.rows(), J.cols());
      Eigen::JacobiSVD<Eigen::MatrixXd> svd;
      svd.compute(J, Eigen::ComputeThinU | Eigen::ComputeThinV);
      Eigen::MatrixXd sigma = Eigen::MatrixXd::Zero(non_redundant_dofs, non_redundant_dofs);
      for (size_t k = 0; k < non_redundant_dofs; k++) {
          if (svd.singularValues()[k] > 0.00001)
              sigma(k, k) = 1 / svd.singularValues()[k];
          else
              sigma(k, k) = 0;
      }

      Eigen::MatrixXd invJp = svd.matrixV() * sigma * svd.matrixU().transpose();

      return invJp;
  }


private:
    rclcpp::TimerBase::SharedPtr m_update_timer;

};

}
