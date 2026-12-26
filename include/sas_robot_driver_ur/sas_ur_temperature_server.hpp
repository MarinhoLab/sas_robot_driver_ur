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
#pragma once
/**
 * The temperatures of a UR e-Series robot, published by sas_robot_driver_ur:
 *   <prefix>/get/tool_temperature    sensor_msgs/Temperature, degrees Celsius, the tool
 *                                    flange (where the e-Series force/torque sensor sits)
 *   <prefix>/get/joint_temperatures  std_msgs/Float64MultiArray, degrees Celsius, six
 *                                    joints, base to wrist 3
 * Read them with sas::URTemperatureClient.
 */
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/temperature.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <Eigen/Dense>
#include <sas_core/sas_object.hpp>

namespace sas
{

class URTemperatureServer : private sas::Object
{
private:
    std::shared_ptr<rclcpp::Node> node_;
    const std::string topic_prefix_;
    rclcpp::Publisher<sensor_msgs::msg::Temperature>::SharedPtr publisher_tool_temperature_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr publisher_joint_temperatures_;

public:
    URTemperatureServer() = delete;
    URTemperatureServer(const URTemperatureServer&) = delete;
    URTemperatureServer(const std::shared_ptr<rclcpp::Node>& node, const std::string& topic_prefix = "GET_FROM_NODE");

    /**
     * @brief Publish the temperatures.
     * @param tool_temperature The tool flange's temperature, degrees Celsius.
     * @param joint_temperatures The joints' temperatures, degrees Celsius, base to wrist 3.
     */
    void send_temperatures(const double& tool_temperature, const Eigen::VectorXd& joint_temperatures) const;

    [[nodiscard]] std::string get_topic_prefix() const;
};

}  // namespace sas
