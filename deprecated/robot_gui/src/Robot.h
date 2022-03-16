#pragma once

#include <RobotInterface.h>
#include <BBox.h>
#include <GL/glew.h>
#include <GL/gl.h>
#include <GL/glu.h>
#include <GL/glut.h>
#include <GL/freeglut_std.h>
#include <GL/freeglut_ext.h>
#include <robot_msgs/srv/robot_model.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

namespace robot {

using namespace std::chrono_literals;

class Mesh {
public:
    std::vector<double> position;
    std::vector<unsigned> triangles;

    void draw () {
        glVertexPointer(3, GL_DOUBLE, 0, &position[0]);
        glDrawElements(GL_TRIANGLES, triangles.size(), GL_UNSIGNED_INT, &triangles[0]);
    }
};

class Robot {
public:
    rclcpp::Client<robot_msgs::srv::RobotModel>::SharedPtr s_client;
    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr r_joints_sub;

    Robot(const char * robot, std::shared_ptr<rclcpp::Node> node) {
        std::string topic_robot_model = std::string("/") + robot + std::string("/model");
        std::string topic_robot_joint = std::string("/") + robot + std::string("/output/joint");

        s_client = node->create_client<robot_msgs::srv::RobotModel>(topic_robot_model);

        auto request = std::make_shared<robot_msgs::srv::RobotModel::Request>();

        while (!s_client->wait_for_service(1s)) {
          if (!rclcpp::ok()) {
            RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Interrupted while waiting for the service. Exiting.");
            return;
          }
          RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "service " +  topic_robot_model + " not available, waiting again...");
        }

        auto future = s_client->async_send_request(request);
        if (rclcpp::spin_until_future_complete(node, future) != rclcpp::FutureReturnCode::SUCCESS) {
            RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Failed to call service add_two_ints");
        }
        readModel(future.get());

        r_joints_sub = node->create_subscription<std_msgs::msg::Float64MultiArray>(topic_robot_joint, 1,
        [=](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
          m_actualJoints.resize(msg->data.size());
          for (unsigned i=0;i<msg->data.size();i++) m_actualJoints[i] = msg->data[i];
        });

//        std_msgs::msg::Float64MultiArray message = r_joints_sub->create_message();
//        std::cout << "MESSAGE = ";
//        for (unsigned i=0;i<message.data.size();i++) std::cout << message.data[i] << " ";
//        std::cout << std::endl;




//        auto parameters_client = std::make_shared<rclcpp::SyncParametersClient>(node, robot);
//        while (!parameters_client->wait_for_service(1s)) {
//          if (!rclcpp::ok()) {
//            RCLCPP_ERROR(this->get_logger(), "Interrupted while waiting for the service. Exiting.");
//            rclcpp::shutdown();
//          }
//          RCLCPP_INFO(this->get_logger(), "service not available, waiting again...");
//        }
//        auto parameters = parameters_client->get_parameters({"remote_param1", "remote_param2"});
    }

    template<class MESSAGE>
    void readModel(MESSAGE & message) {
        auto result = message.get();

        m_actualJoints.resize(result->theta.size());
        for (unsigned i=0;i<m_actualJoints.size();i++) m_actualJoints[i] = 0.0;

        modified = result->modified;
        theta.resize(result->theta.size());
        alpha.resize(result->alpha.size());
        offset.resize(result->offset.size());
        length.resize(result->length.size());

        for (unsigned i=0;i<theta.size();i++) theta[i] = result->theta[i];
        for (unsigned i=0;i<alpha.size();i++) alpha[i] = result->alpha[i];
        for (unsigned i=0;i<offset.size();i++) offset[i] = result->offset[i];
        for (unsigned i=0;i<length.size();i++) length[i] = result->length[i];

        meshes.resize(result->meshes.size());
        for (unsigned i=0;i<result->meshes.size();i++) {
            Mesh & mesh = meshes[i];
            mesh.position.resize(result->meshes[i].position.size());
            mesh.triangles.resize(result->meshes[i].triangles.size());

            for (unsigned j=0;j<mesh.position.size();j++) mesh.position[j] = result->meshes[i].position[j];
            for (unsigned j=0;j<mesh.triangles.size();j++) mesh.triangles[j] = result->meshes[i].triangles[j];
        }

    }

    void internalBBox(BBox & res, const std::vector<double> & X, const Rigid & M1) {
        for (unsigned j=0;j<X.size();j+=3) {
            Eigen::Vector3d pos(X[j],X[j+1],X[j+2]);
            res.include(M1.orientation * pos + M1.center);
        }
    }

    BBox computeBBox() {
        BBox res;

        Rigid T;
        internalBBox(res,meshes[0].position,T);
        for (unsigned i=0;i<m_actualJoints.size();i++) {
            Rigid M1 = RobotInterface::getLinkTransformation(modified,theta[i],alpha[i],offset[i],length[i],m_actualJoints[i]);

            T.center = T.center + T.orientation * M1.center;
            T.orientation = T.orientation * M1.orientation;

            internalBBox(res,meshes[i+1].position,T);
        }

        return res;
    }

    void writeOpenGlMatrix(Rigid R, double * res) const {
      Eigen::Matrix3d M = R.orientation.toRotationMatrix();
      for (unsigned j=0;j<3;j++) {
          for (unsigned i=0;i<3;i++)
              res[i*4+j] = M(j,i);
      }

      res[3*4+0]=R.center(0);
      res[3*4+1]=R.center(1);
      res[3*4+2]=R.center(2);


      res[0*4+3]=0;
      res[1*4+3]=0;
      res[2*4+3]=0;
      res[3*4+3]=1;
    }

    void draw() {
        if (meshes.empty()) return;

        glMatrixMode(GL_MODELVIEW);
        glPushMatrix();

        //  glDisable(GL_LIGHTING);
        glEnable(GL_LIGHTING);
//        glEnable(GL_CULL_FACE);
//        glDisable(GL_LIGHTING);
//        glDisable(GL_CULL_FACE);
        glColor3f(1.0,1.0,1.0);

        meshes[0].draw();
        for (unsigned i=0;i<m_actualJoints.size();i++) {
            Rigid M1 = RobotInterface::getLinkTransformation(modified,theta[i],alpha[i],offset[i],length[i],m_actualJoints[i]);
            double N[4][4];
            writeOpenGlMatrix(M1,(double*)N);
            glMultMatrixd((double*)N);
            meshes[i+1].draw();
        }

        glPopMatrix();
//        glDisable(GL_LIGHTING);
    }

private:

    bool modified;
    std::vector<double> theta;
    std::vector<double> alpha;
    std::vector<double> offset;
    std::vector<double> length;
    std::vector<Mesh> meshes;

    Eigen::VectorXd m_actualJoints;
};

}
