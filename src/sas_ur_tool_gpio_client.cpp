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
# ################################################################*/
#include "sas_robot_driver_ur/sas_ur_tool_gpio_client.hpp"
#include <cstdint>

namespace sas
{

URToolGPIOClient::URToolGPIOClient(const std::shared_ptr<rclcpp::Node>& node, const std::string& topic_prefix)
    : sas::Object("sas::URToolGPIOClient"),
      node_(node),
      topic_prefix_(topic_prefix == "GET_FROM_NODE" ? node->get_name() : topic_prefix)
{
    RCLCPP_INFO_STREAM(node_->get_logger(), "::Initializing " + get_class_name() + " with prefix " + topic_prefix_);
    publisher_tool_gpio_ =
        node->create_publisher<std_msgs::msg::ByteMultiArray>(topic_prefix_ + "/set/tool_gpio", 1);
}

void URToolGPIOClient::send_tool_gpio(const std::array<bool, 2>& tool_gpio) const
{
    std_msgs::msg::ByteMultiArray msg;
    msg.data = {static_cast<uint8_t>(tool_gpio[0] ? 1 : 0), static_cast<uint8_t>(tool_gpio[1] ? 1 : 0)};
    publisher_tool_gpio_->publish(msg);
}

std::string URToolGPIOClient::get_topic_prefix() const
{
    return topic_prefix_;
}

}  // namespace sas
