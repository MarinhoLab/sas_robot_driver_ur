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
#include <pybind11/pybind11.h>
#include <pybind11/eigen.h>
#include <pybind11/stl.h>

#include "sas_robot_driver_ur/sas_ur_temperature_client.hpp"
#include "sas_robot_driver_ur/sas_ur_temperature_server.hpp"
#include "sas_robot_driver_ur/sas_ur_tool_gpio_client.hpp"
#include "sas_robot_driver_ur/sas_ur_tool_gpio_server.hpp"

namespace py = pybind11;
using UTC = sas::URTemperatureClient;
using UTS = sas::URTemperatureServer;
using UGC = sas::URToolGPIOClient;
using UGS = sas::URToolGPIOServer;

PYBIND11_MODULE(_sas_robot_driver_ur, m)
{
    py::class_<UTC>(m, "URTemperatureClient")
        .def(py::init<const std::shared_ptr<rclcpp::Node>&, const std::string&>(), py::arg("node"),
             py::arg("topic_prefix") = "GET_FROM_NODE")
        .def("is_enabled", &UTC::is_enabled)
        .def("get_tool_temperature", &UTC::get_tool_temperature)
        .def("get_joint_temperatures", &UTC::get_joint_temperatures)
        .def("get_time_since_last_reading", &UTC::get_time_since_last_reading)
        .def("get_topic_prefix", &UTC::get_topic_prefix);

    py::class_<UTS>(m, "URTemperatureServer")
        .def(py::init<const std::shared_ptr<rclcpp::Node>&, const std::string&>(), py::arg("node"),
             py::arg("topic_prefix") = "GET_FROM_NODE")
        .def("send_temperatures", &UTS::send_temperatures, py::arg("tool_temperature"), py::arg("joint_temperatures"))
        .def("get_topic_prefix", &UTS::get_topic_prefix);

    py::class_<UGC>(m, "URToolGPIOClient")
        .def(py::init<const std::shared_ptr<rclcpp::Node>&, const std::string&>(), py::arg("node"),
             py::arg("topic_prefix") = "GET_FROM_NODE")
        .def("send_tool_gpio", &UGC::send_tool_gpio, py::arg("tool_gpio"))
        .def("get_topic_prefix", &UGC::get_topic_prefix);

    py::class_<UGS>(m, "URToolGPIOServer")
        .def(py::init<const std::shared_ptr<rclcpp::Node>&, const std::string&>(), py::arg("node"),
             py::arg("topic_prefix") = "GET_FROM_NODE")
        .def("has_target_tool_gpio", &UGS::has_target_tool_gpio)
        .def("get_target_tool_gpio", &UGS::get_target_tool_gpio)
        .def("get_topic_prefix", &UGS::get_topic_prefix);
}
