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
 * Reads the temperatures a sas::URTemperatureServer publishes (see
 * sas_ur_temperature_server.hpp): the tool flange's and the six joints', in degrees Celsius.
 */
#include <atomic>
#include <chrono>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/temperature.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <Eigen/Dense>
#include <sas_core/sas_object.hpp>

namespace sas
{

class URTemperatureClient : private sas::Object
{
private:
    std::shared_ptr<rclcpp::Node> node_;
    const std::string topic_prefix_;
    rclcpp::Subscription<sensor_msgs::msg::Temperature>::SharedPtr subscriber_tool_temperature_;
    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr subscriber_joint_temperatures_;

    mutable std::mutex mutex_;
    std::atomic_bool tool_received_;
    std::atomic_bool joints_received_;
    std::atomic_bool enabled_;
    double tool_temperature_;
    Eigen::VectorXd joint_temperatures_;
    std::atomic<std::chrono::steady_clock::rep> last_reading_ticks_;

    void _callback_tool_temperature(const sensor_msgs::msg::Temperature& msg);
    void _callback_joint_temperatures(const std_msgs::msg::Float64MultiArray& msg);
    void _update_enabled();

public:
    URTemperatureClient() = delete;
    URTemperatureClient(const URTemperatureClient&) = delete;
    URTemperatureClient(const std::shared_ptr<rclcpp::Node>& node, const std::string& topic_prefix = "GET_FROM_NODE");

    /**
     * @brief Whether both temperatures have been received at least once.
     */
    bool is_enabled() const;

    /**
     * @brief The tool flange's temperature, degrees Celsius.
     * @throws std::runtime_error before the first reading.
     */
    double get_tool_temperature() const;

    /**
     * @brief The six joints' temperatures, degrees Celsius, base to wrist 3.
     * @throws std::runtime_error before the first reading.
     */
    Eigen::VectorXd get_joint_temperatures() const;

    /**
     * @brief Seconds since the latest temperature message arrived (steady clock).
     * @throws std::runtime_error before the first reading.
     */
    double get_time_since_last_reading() const;

    std::string get_topic_prefix() const;
};

}  // namespace sas
