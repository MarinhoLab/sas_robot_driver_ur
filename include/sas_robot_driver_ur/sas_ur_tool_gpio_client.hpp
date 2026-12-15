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
 * Commands the tool (wrist) digital outputs read by a sas::URToolGPIOServer (see
 * sas_ur_tool_gpio_server.hpp): two booleans, tool digital outputs 0 and 1, published on
 * <prefix>/set/tool_gpio (std_msgs/msg/ByteMultiArray, 2 elements, 0 or 1).
 */
#include <array>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/byte_multi_array.hpp>
#include <sas_core/sas_object.hpp>

namespace sas
{

class URToolGPIOClient : private sas::Object
{
private:
    std::shared_ptr<rclcpp::Node> node_;
    const std::string topic_prefix_;
    rclcpp::Publisher<std_msgs::msg::ByteMultiArray>::SharedPtr publisher_tool_gpio_;

public:
    URToolGPIOClient() = delete;
    URToolGPIOClient(const URToolGPIOClient&) = delete;
    URToolGPIOClient(const std::shared_ptr<rclcpp::Node>& node, const std::string& topic_prefix = "GET_FROM_NODE");

    /**
     * @brief Command the tool digital outputs.
     * @param tool_gpio std::array<bool, 2> with the desired value of tool digital outputs 0 and 1.
     */
    void send_tool_gpio(const std::array<bool, 2>& tool_gpio) const;

    std::string get_topic_prefix() const;
};

}  // namespace sas
