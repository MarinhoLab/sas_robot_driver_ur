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
#include "sas_robot_driver_ur/sas_ur_tool_gpio_server.hpp"
#include <string>

using std::placeholders::_1;

namespace sas
{

URToolGPIOServer::URToolGPIOServer(const std::shared_ptr<rclcpp::Node>& node, const std::string& topic_prefix)
    : sas::Object("sas::URToolGPIOServer"),
      node_(node),
      topic_prefix_(topic_prefix == "GET_FROM_NODE" ? node->get_name() : topic_prefix),
      received_(false),
      target_tool_gpio_{}
{
    RCLCPP_INFO_STREAM(node_->get_logger(), "::Initializing " + get_class_name() + " with prefix " + topic_prefix_);
    subscriber_tool_gpio_ = node->create_subscription<std_msgs::msg::ByteMultiArray>(
        topic_prefix_ + "/set/tool_gpio", 1, std::bind(&URToolGPIOServer::_callback_tool_gpio, this, _1));
}

void URToolGPIOServer::_callback_tool_gpio(const std_msgs::msg::ByteMultiArray& msg)
{
    if (msg.data.size() != 2)
    {
        RCLCPP_WARN_STREAM(node_->get_logger(), "::" + get_class_name() + "::Ignoring " + topic_prefix_ +
                                                     "/set/tool_gpio message with " +
                                                     std::to_string(msg.data.size()) + " elements. Expected 2.");
        return;
    }

    {
        std::scoped_lock lock(mutex_);
        target_tool_gpio_ = {msg.data[0] != 0, msg.data[1] != 0};
    }
    received_ = true;
}

bool URToolGPIOServer::has_target_tool_gpio() const
{
    return received_;
}

std::array<bool, 2> URToolGPIOServer::get_target_tool_gpio() const
{
    if (!received_)
        throw std::runtime_error(get_class_name() + "::get_target_tool_gpio() before the first command.");
    std::scoped_lock lock(mutex_);
    return target_tool_gpio_;
}

std::string URToolGPIOServer::get_topic_prefix() const
{
    return topic_prefix_;
}

}  // namespace sas
