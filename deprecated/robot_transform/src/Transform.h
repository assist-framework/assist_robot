#pragma once

#include <unistd.h>
#include <memory>
#include <RobotInterface.h>
#include <RobotModel.h>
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

class Transform : public rclcpp::Node {
public:

    rclcpp::Service<robot_msgs::srv::RobotModel>::SharedPtr s_robot_model;
    rclcpp::Client<robot_msgs::srv::RobotModel>::SharedPtr s_client;

    Transform(std::string name, const char * robot, const rclcpp::NodeOptions &options) : Node(name,options) {
        std::string service_model = std::string(get_name()) + "/model";
        s_robot_model = this->create_service<robot_msgs::srv::RobotModel>(service_model.c_str(),std::bind(&Transform::fwdModel,this,std::placeholders::_1,std::placeholders::_2));

        std::string robot_model = std::string(robot) + "/model";
        s_client = this->create_client<robot_msgs::srv::RobotModel>(robot_model);
    }

    void fwdModel(const std::shared_ptr<robot_msgs::srv::RobotModel::Request> /*request*/, std::shared_ptr<robot_msgs::srv::RobotModel::Response> msgModel) {
        while (!s_client->wait_for_service(1s)) {
          if (!rclcpp::ok()) {
            RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Interrupted while waiting for the service. Exiting.");
            return;
          }
          RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "service " + std::string(s_robot_model->get_service_name()) + " not available, waiting again...");
        }

        auto request = std::make_shared<robot_msgs::srv::RobotModel::Request>();
        auto future = s_client->async_send_request(request);
        if (rclcpp::spin_until_future_complete(this->get_node_base_interface(), future) != rclcpp::FutureReturnCode::SUCCESS) {
            RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Failed to call service add_two_ints");
        }

        msgModel = future.get();
    }

};

}
