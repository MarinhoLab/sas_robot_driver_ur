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
#include "sas_robot_driver_ur/sas_ur_temperature_client.hpp"

namespace sas
{

URTemperatureClient::URTemperatureClient(const std::shared_ptr<rclcpp::Node>& node, const std::string& topic_prefix)
    : sas::Object("sas::URTemperatureClient"),
      node_(node),
      topic_prefix_(topic_prefix == "GET_FROM_NODE" ? node->get_name() : topic_prefix),
      tool_received_(false),
      joints_received_(false),
      enabled_(false),
      tool_temperature_(0.0),
      last_reading_ticks_(0)
{
    RCLCPP_INFO_STREAM(node_->get_logger(), "::Initializing " + get_class_name() + " with prefix " + topic_prefix_);
    subscriber_tool_temperature_ = node->create_subscription<sensor_msgs::msg::Temperature>(
        topic_prefix_ + "/get/tool_temperature", 1,
        [this](const sensor_msgs::msg::Temperature& msg) { _callback_tool_temperature(msg); });
    subscriber_joint_temperatures_ = node->create_subscription<std_msgs::msg::Float64MultiArray>(
        topic_prefix_ + "/get/joint_temperatures", 1,
        [this](const std_msgs::msg::Float64MultiArray& msg) { _callback_joint_temperatures(msg); });
}

void URTemperatureClient::_update_enabled()
{
    last_reading_ticks_ = std::chrono::steady_clock::now().time_since_epoch().count();
    if (!enabled_ && tool_received_ && joints_received_)
    {
        enabled_ = true;
        RCLCPP_INFO_STREAM(node_->get_logger(), "::" + get_class_name() + " enabled.");
    }
}

void URTemperatureClient::_callback_tool_temperature(const sensor_msgs::msg::Temperature& msg)
{
    {
        const std::scoped_lock lock(mutex_);
        tool_temperature_ = msg.temperature;
    }
    tool_received_ = true;
    _update_enabled();
}

void URTemperatureClient::_callback_joint_temperatures(const std_msgs::msg::Float64MultiArray& msg)
{
    {
        const std::scoped_lock lock(mutex_);
        joint_temperatures_ =
            Eigen::Map<const Eigen::VectorXd>(msg.data.data(), static_cast<Eigen::Index>(msg.data.size()));
    }
    joints_received_ = true;
    _update_enabled();
}

bool URTemperatureClient::is_enabled() const
{
    return enabled_;
}

double URTemperatureClient::get_tool_temperature() const
{
    if (!tool_received_)
        throw std::runtime_error(get_class_name() + "::get_tool_temperature() before the first reading.");
    const std::scoped_lock lock(mutex_);
    return tool_temperature_;
}

Eigen::VectorXd URTemperatureClient::get_joint_temperatures() const
{
    if (!joints_received_)
        throw std::runtime_error(get_class_name() + "::get_joint_temperatures() before the first reading.");
    const std::scoped_lock lock(mutex_);
    return joint_temperatures_;
}

double URTemperatureClient::get_time_since_last_reading() const
{
    if (!tool_received_ && !joints_received_)
        throw std::runtime_error(get_class_name() + "::get_time_since_last_reading() before the first reading.");
    const auto last = std::chrono::steady_clock::time_point(std::chrono::steady_clock::duration(last_reading_ticks_));
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - last).count();
}

std::string URTemperatureClient::get_topic_prefix() const
{
    return topic_prefix_;
}

}  // namespace sas
