/*
# Copyright (c) 2026 Murilo Marques Marinho
#
#    This file is part of sas_robot_driver_ur.
#
#    sas_robot_driver_ur is free software: you can redistribute it and/or modify
#    it under the terms of the GNU Lesser General Public License as published by
#    the Free Software Foundation, either version 3 of the License, or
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
# ################################################################
# Contributors:
#
#   1. Erwin Lopez (erwin.lopez@manchester.ac.uk)
#      Original single-node tool GPIO implementation that this Server/Client pair replaces
#
# ################################################################*/
#pragma once
/**
 * Receives tool (wrist) digital output commands published by a sas::URToolGPIOClient (see
 * sas_ur_tool_gpio_client.hpp) on <prefix>/set/tool_gpio (std_msgs/msg/ByteMultiArray, 2
 * elements, 0 or 1) and makes the latest one available to sas_robot_driver_ur_node, which
 * forwards it to RobotDriverUR::set_tool_gpio() from the control loop.
 */
#include <array>
#include <atomic>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/byte_multi_array.hpp>
#include <sas_core/sas_object.hpp>

namespace sas
{

class URToolGPIOServer : private sas::Object
{
private:
    std::shared_ptr<rclcpp::Node> node_;
    const std::string topic_prefix_;
    rclcpp::Subscription<std_msgs::msg::ByteMultiArray>::SharedPtr subscriber_tool_gpio_;

    mutable std::mutex mutex_;
    std::atomic_bool received_;
    std::array<bool, 2> target_tool_gpio_;

    void _callback_tool_gpio(const std_msgs::msg::ByteMultiArray& msg);

public:
    URToolGPIOServer() = delete;
    URToolGPIOServer(const URToolGPIOServer&) = delete;
    URToolGPIOServer(const std::shared_ptr<rclcpp::Node>& node, const std::string& topic_prefix = "GET_FROM_NODE");

    /**
     * @brief Whether a tool GPIO command has been received at least once.
     */
    bool has_target_tool_gpio() const;

    /**
     * @brief Get the last received commanded value of tool digital outputs 0 and 1.
     * @throws std::runtime_error before the first command is received.
     */
    std::array<bool, 2> get_target_tool_gpio() const;

    std::string get_topic_prefix() const;
};

}  // namespace sas
