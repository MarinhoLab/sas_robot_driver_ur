/*
# Copyright (c) 2026 Murilo Marques Marinho
#
#    This file is part of sas_robot_driver_ur.
#
#    sas_robot_driver_ur is free software: you can redistribute it and/or modify
#    it under the terms of the GNU Lesser General Public License as published by
#    the Free Software Foundation, either version 2.1 of the License, or
#    (at your option) any later version.
#
#    sas_robot_driver_ur is distributed in the hope that it will be useful,
#    but WITHOUT ANY WARRANTY; without even the implied warranty of
#    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
#    GNU Lesser General Public License for more details.
#
#    You should have received a copy of the GNU Lesser General Public License
#    along with sas_robot_driver_ur.  If not, see <https://www.gnu.org/licenses/>.
#
# ################################################################
#
#   Author: Murilo M. Marinho, email: murilomarinho@ieee.org
#
# ################################################################*/
#include "sas_robot_driver_ur/sas_ur_temperature_server.hpp"

namespace sas
{

URTemperatureServer::URTemperatureServer(const std::shared_ptr<rclcpp::Node>& node, const std::string& topic_prefix)
    : sas::Object("sas::URTemperatureServer"),
      node_(node),
      topic_prefix_(topic_prefix == "GET_FROM_NODE" ? node->get_name() : topic_prefix)
{
    RCLCPP_INFO_STREAM(node_->get_logger(), "::Initializing " + get_class_name() + " with prefix " + topic_prefix_);
    publisher_tool_temperature_ =
        node->create_publisher<sensor_msgs::msg::Temperature>(topic_prefix_ + "/get/tool_temperature", 1);
    publisher_joint_temperatures_ =
        node->create_publisher<std_msgs::msg::Float64MultiArray>(topic_prefix_ + "/get/joint_temperatures", 1);
}

void URTemperatureServer::send_temperatures(const double& tool_temperature,
                                            const Eigen::VectorXd& joint_temperatures) const
{
    sensor_msgs::msg::Temperature tool;
    tool.header.stamp = node_->now();
    tool.temperature = tool_temperature;
    tool.variance = 0.0;  // unknown
    publisher_tool_temperature_->publish(tool);

    std_msgs::msg::Float64MultiArray joints;
    joints.data.assign(joint_temperatures.data(), joint_temperatures.data() + joint_temperatures.size());
    publisher_joint_temperatures_->publish(joints);
}

std::string URTemperatureServer::get_topic_prefix() const
{
    return topic_prefix_;
}

}  // namespace sas
