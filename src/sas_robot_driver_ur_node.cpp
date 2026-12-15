/*
# Copyright (c) 2016-2024 Murilo Marques Marinho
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
#   Based on sas_robot_driver_kuka
#
# ################################################################*/
#include <rclcpp/rclcpp.hpp>
#include <sas_robot_driver/sas_robot_driver_ros.hpp>
#include <sas_common/sas_common.hpp>
#include <sas_core/eigen3_std_conversions.hpp>
#include <sas_robot_driver_ur/sas_robot_driver_ur.hpp>
#include <sas_force_sensor/sas_force_sensor_server.hpp>
#include <sas_robot_driver_ur/sas_ur_temperature_server.hpp>
#include <sas_robot_driver_ur/sas_ur_tool_gpio_server.hpp>
#include <chrono>
#include <dqrobotics/utils/DQ_Math.h>

using namespace DQ_robotics;

/*********************************************
 * SIGNAL HANDLER
 * *******************************************/
#include <signal.h>
static std::atomic_bool kill_this_process(false);
void sig_int_handler(int)
{
    kill_this_process = true;
}

int main(int argc, char** argv)
{
    if (signal(SIGINT, sig_int_handler) == SIG_ERR)
    {
        throw std::runtime_error("::Error setting the signal int handler.");
    }

    rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);

    auto node = std::make_shared<rclcpp::Node>("sas_robot_driver_ur");

    try
    {
        RCLCPP_INFO_STREAM_ONCE(node->get_logger(), "::Loading parameters from parameter server.");

        sas::RobotDriverURConfiguration configuration;

        //configuration.ip = "192.168.1.245";
        //configuration.script_file = "/home/b40617mm/ros2_ws/install/sas_robot_driver_ur/share/sas_robot_driver_ur/external_control.urscript";
        //configuration.output_recipe = "/home/b40617mm/ros2_ws/install/sas_robot_driver_ur/share/sas_robot_driver_ur/rtde_output_recipe.txt";
        //configuration.input_recipe = "/home/b40617mm/ros2_ws/install/sas_robot_driver_ur/share/sas_robot_driver_ur/rtde_input_recipe.txt";
        //configuration.calibration_checksum = "calib_12788084448423163542";
        sas::get_ros_parameter(node, "ip", configuration.ip);
        sas::get_ros_parameter(node, "script_file", configuration.script_file);
        sas::get_ros_parameter(node, "output_recipe", configuration.output_recipe);
        sas::get_ros_parameter(node, "input_recipe", configuration.input_recipe);
        sas::get_ros_parameter(node, "calibration_checksum", configuration.calibration_checksum);

        sas::get_ros_optional_parameter(node, "turn_robot_off_on_connect", configuration.turn_robot_off_on_connect,
                                        true);
        sas::get_ros_optional_parameter(node, "turn_robot_off_on_disconnect",
                                        configuration.turn_robot_off_on_disconnect, true);
        sas::get_ros_optional_parameter(node, "monitoring_mode", configuration.monitoring_mode, false);
        sas::get_ros_optional_parameter(node, "tool_gpio_enable", configuration.tool_gpio_enable, false);

        //std::vector<double> joint_limits_min{-360.0, -360.0, -360.0, -360.0, -360.0, -720.0};
        //std::vector<double> joint_limits_max{360.0, 360.0, 360.0, 360.0, 360.0, 720.0};
        std::vector<double> joint_limits_min;
        std::vector<double> joint_limits_max;
        sas::get_ros_parameter(node, "joint_limits_min", joint_limits_min);
        sas::get_ros_parameter(node, "joint_limits_max", joint_limits_max);
        configuration.joint_limits = {deg2rad(sas::std_vector_double_to_vectorxd(joint_limits_min)),
                                      deg2rad(sas::std_vector_double_to_vectorxd(joint_limits_max))};

        sas::RobotDriverROSConfiguration robot_driver_ros_configuration;
        //robot_driver_ros_configuration.thread_sampling_time_sec = 0.001;
        sas::get_ros_parameter(node, "thread_sampling_time_sec",
                               robot_driver_ros_configuration.thread_sampling_time_sec);
        robot_driver_ros_configuration.robot_driver_provider_prefix = node->get_name();

        RCLCPP_INFO_STREAM_ONCE(node->get_logger(), "::Parameters OK.");

        RCLCPP_INFO_STREAM_ONCE(node->get_logger(), "::Instantiating RobotDriverUR.");
        auto shutdown_signaler = std::make_shared<marinholab::sas::core::ShutdownSignaler>(&kill_this_process);
        auto robot_driver_ur = std::make_shared<sas::RobotDriverUR>(configuration, shutdown_signaler);

        RCLCPP_INFO_STREAM_ONCE(node->get_logger(), "::Instantiating ForceSensorServer.");
        sas::ForceSensorServer force_sensor_server(node, robot_driver_ros_configuration.robot_driver_provider_prefix);

        // Reads the TCP force/torque already collected by RobotDriverUR and publishes it through the
        // ForceSensorServer. This callback is compatible with RobotDriver::set_control_loop_callback(),
        // i.e. it takes no arguments and returns void, so RobotDriverROS::control_loop() will call it
        // once per control loop iteration.
        // The flange F/T sensor's raw reading (RTDE ft_raw_wrench, before the controller's
        // payload compensation and zero), on a second ForceSensorServer at <prefix>/raw:
        // read it with sas::ForceSensorClient(node, "<prefix>/raw"). It accepts no zero signal.
        RCLCPP_INFO_STREAM_ONCE(node->get_logger(), "::Instantiating the raw ForceSensorServer.");
        sas::ForceSensorServer raw_force_sensor_server(
            node, robot_driver_ros_configuration.robot_driver_provider_prefix + "/raw");

        // The tool flange's and the joints' temperatures (RTDE tool_temperature and
        // joint_temperatures), published at 10 Hz once the robot delivers them; read them
        // with sas::URTemperatureClient.
        RCLCPP_INFO_STREAM_ONCE(node->get_logger(), "::Instantiating URTemperatureServer.");
        sas::URTemperatureServer temperature_server(node, robot_driver_ros_configuration.robot_driver_provider_prefix);
        auto last_temperature_publish = std::chrono::steady_clock::time_point{};

        // Tool (wrist) digital outputs 0 and 1: commanded by a sas::URToolGPIOClient on
        // <prefix>/set/tool_gpio and forwarded to RobotDriverUR::set_tool_gpio() below. The
        // subscription callback is processed by rclcpp::spin_some() inside
        // RobotDriverROS::control_loop(), in the same thread as the control loop callback,
        // so no extra locking is needed here.
        std::unique_ptr<sas::URToolGPIOServer> tool_gpio_server;
        if (configuration.tool_gpio_enable)
        {
            RCLCPP_INFO_STREAM_ONCE(node->get_logger(), "::Instantiating URToolGPIOServer.");
            tool_gpio_server = std::make_unique<sas::URToolGPIOServer>(
                node, robot_driver_ros_configuration.robot_driver_provider_prefix);
        }

        robot_driver_ur->set_control_loop_callback(
            [robot_driver_ur, &force_sensor_server, &raw_force_sensor_server, &temperature_server,
             &last_temperature_publish, &tool_gpio_server]()
            {
                const DQ force(robot_driver_ur->get_tcp_force());
                const DQ torque(robot_driver_ur->get_tcp_torque());
                force_sensor_server.send_force_torque(force, torque);

                if (robot_driver_ur->has_raw_ft_wrench())
                {
                    raw_force_sensor_server.send_force_torque(DQ(robot_driver_ur->get_raw_ft_force()),
                                                              DQ(robot_driver_ur->get_raw_ft_torque()));
                }

                const auto now = std::chrono::steady_clock::now();
                if (robot_driver_ur->has_temperatures() &&
                    now - last_temperature_publish >= std::chrono::milliseconds(100))
                {
                    temperature_server.send_temperatures(robot_driver_ur->get_tool_temperature(),
                                                         robot_driver_ur->get_joint_temperatures());
                    last_temperature_publish = now;
                }

                if (tool_gpio_server && tool_gpio_server->has_target_tool_gpio())
                    robot_driver_ur->set_tool_gpio(tool_gpio_server->get_target_tool_gpio());
            });

        // Zero requests from any sas::ForceSensorClient (send_zero_signal()) zero the
        // embedded estimate on the robot (URScript zero_ftsensor()). Called from the
        // thread spinning the node, i.e. the control loop below.
        force_sensor_server.set_zero_callback([robot_driver_ur]() { robot_driver_ur->zero_ft_sensor(); });

        RCLCPP_INFO_STREAM_ONCE(node->get_logger(), "::Instantiating RobotDriverROS.");
        sas::RobotDriverROS robot_driver_ros(node, robot_driver_ur, robot_driver_ros_configuration, shutdown_signaler);
        robot_driver_ros.control_loop();
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR_STREAM_ONCE(node->get_logger(), std::string("::Exception::") + e.what());
    }

    return 0;
}
