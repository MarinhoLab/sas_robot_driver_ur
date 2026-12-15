#pragma once
/*
# Copyright (c) 2016-2024 Murilo Marques Marinho
#
#    This file is part of sas_robot_driver_kuka.
#
#    sas_robot_driver_kuka is free software: you can redistribute it and/or modify
#    it under the terms of the GNU Lesser General Public License as published by
#    the Free Software Foundation, either version 3 of the License, or
#    (at your option) any later version.
#
#    sas_robot_driver_kuka is distributed in the hope that it will be useful,
#    but WITHOUT ANY WARRANTY; without even the implied warranty of
#    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
#    GNU Lesser General Public License for more details.
#
#    You should have received a copy of the GNU Lesser General Public License
#    along with sas_robot_driver_kuka.  If not, see <https://www.gnu.org/licenses/>.
#
# ################################################################
#
#   Author: Murilo M. Marinho, email: murilomarinho@ieee.org
#   Based on sas_robot_driver_denso.h
#
# ################################################################*/

#include <array>
#include <memory>
#include <thread>

#include <sas_core/sas_robot_driver.hpp>
#include <marinholab/sas/core/sas_shutdown_signaler.hpp>

namespace sas
{

struct RobotDriverURConfiguration
{
    // Examples from UR
    //const std::string DEFAULT_ROBOT_IP = "192.168.56.101";
    //const std::string SCRIPT_FILE = "resources/external_control.urscript";
    //const std::string OUTPUT_RECIPE = "examples/resources/rtde_output_recipe.txt";
    //const std::string INPUT_RECIPE = "examples/resources/rtde_input_recipe.txt";
    //const std::string CALIBRATION_CHECKSUM = "calib_12788084448423163542";

    std::string ip;
    std::string script_file;
    std::string output_recipe;
    std::string input_recipe;
    std::string calibration_checksum;
    std::tuple<Eigen::VectorXd, Eigen::VectorXd> joint_limits;

    bool turn_robot_off_on_connect = true;
    bool turn_robot_off_on_disconnect = true;

    // When true, the driver only streams joint feedback (RTDE): no dashboard
    // commands (stop/power on/power off/brake release) are sent and the external
    // control program is not started, so the teach pendant keeps full control
    // (e.g. free-drive) while the driver reads joint states.
    bool monitoring_mode = false;

    // When true, RobotDriverUR::set_tool_gpio()/get_tool_gpio() can be used to command/read the
    // tool (wrist) digital outputs 0 and 1. Not allowed together with monitoring_mode, which sends
    // no commands to the robot. ROS 2 wiring (subscribing to commands from a sas::URToolGPIOClient)
    // lives in sas::URToolGPIOServer, kept out of this class since it has no ROS 2 dependency.
    bool tool_gpio_enable = false;
};

class RobotDriverUR : public RobotDriver
{
private:
    RobotDriverURConfiguration configuration_;
    std::thread fri_thread_;

    //Implementation details that depend on FRI source files.
    class Impl;
    std::unique_ptr<Impl> impl_;
    
    /**
     * @brief Block until the external control program has connected to the reverse interface, which
     * joint commands are sent over. Returns early if a shutdown is requested.
     * @throws std::runtime_error if the program does not connect within 10 s.
     */
    void wait_for_reverse_interface_connection();

public:
    RobotDriverUR(const RobotDriverUR&) = delete;
    RobotDriverUR() = delete;
    ~RobotDriverUR();

    RobotDriverUR(const RobotDriverURConfiguration& configuration,
                  const std::shared_ptr<marinholab::sas::core::ShutdownSignaler>& shutdown_signaler);

    Eigen::VectorXd get_joint_positions() override;
    void set_target_joint_positions(const Eigen::VectorXd& desired_joint_positions_rad) override;

    Eigen::VectorXd get_joint_velocities() override;
    //void set_target_joint_velocities(const Eigen::VectorXd& desired_joint_velocities_rads) override; //Not possible (yet?)

    /**
     * @brief Get the joint torques estimated by the robot controller (RTDE actual_current_as_torque).
     * @return Vector containing the estimated torque (Nm) of each joint.
     * @throws std::runtime_error while no torque sample has been received, e.g. the firmware
     * predates the field or the output recipe does not request it.
     */
    Eigen::VectorXd get_joint_torques() override;

    /**
     * @brief Get the current force estimated at the TCP by the robot controller.
     * @return Vector3d [Fx, Fy, Fz], given in the robot's base frame.
     */
    Eigen::VectorXd get_tcp_force();

    /**
     * @brief Get the current torque (moment) estimated at the TCP by the robot controller.
     * @return Vector3d [Mx, My, Mz], given in the robot's base frame.
     */
    Eigen::VectorXd get_tcp_torque();

    /**
     * @brief Zero the e-Series embedded force/torque estimate (URScript zero_ftsensor()).
     *
     * Sent through the external control program's script command interface, so the
     * driver must be initialized and not in monitoring mode (the pendant owns the
     * robot then). The current reading becomes the new zero: call it only while the
     * tool is at rest and clear of contact.
     * @return true if the command was sent, false otherwise (reason printed).
     */
    bool zero_ft_sensor();

    /**
     * @brief Whether the raw F/T reading has been received (RTDE ft_raw_wrench in the
     * output recipe).
     */
    bool has_raw_ft_wrench() const;

    /**
     * @brief Get the flange F/T sensor's raw force (RTDE ft_raw_wrench), before the
     * controller's payload compensation and zero_ftsensor() offset.
     * @return Vector3d [Fx, Fy, Fz] in N.
     * @throws std::runtime_error while no raw reading has been received.
     */
    Eigen::VectorXd get_raw_ft_force() const;

    /**
     * @brief Get the flange F/T sensor's raw torque (RTDE ft_raw_wrench), as get_raw_ft_force().
     * @return Vector3d [Mx, My, Mz] in Nm.
     * @throws std::runtime_error while no raw reading has been received.
     */
    Eigen::VectorXd get_raw_ft_torque() const;

    /**
     * @brief Whether temperatures have been received (RTDE tool_temperature and
     * joint_temperatures, both in the output recipe).
     */
    bool has_temperatures() const;

    /**
     * @brief Get the temperature of the tool flange, where the e-Series force/torque
     * sensor sits (RTDE tool_temperature).
     * @return The temperature in degrees Celsius.
     * @throws std::runtime_error while no temperature has been received.
     */
    double get_tool_temperature() const;

    /**
     * @brief Get the temperature of each joint (RTDE joint_temperatures).
     * @return Vector with the six joint temperatures in degrees Celsius, base to wrist 3.
     * @throws std::runtime_error while no temperature has been received.
     */
    Eigen::VectorXd get_joint_temperatures() const;

    /**
     * @brief Get the last commanded tool digital output values.
     * @note This is the value most recently passed to set_tool_gpio(), not a read-back from the robot.
     * @return std::array<bool, 2> with the commanded value of tool digital outputs 0 and 1.
     * @throws std::runtime_error if tool_gpio_enable is false.
     */
    std::array<bool, 2> get_tool_gpio() const;

    /**
     * @brief Command the tool digital outputs over RTDE.
     * @note Must be called after initialize() and is meant to be called once per control loop iteration,
     * e.g. from the control loop callback. Only pins whose value changed are written, and at most one pin
     * per call, so a change to both pins takes two calls to reach the robot.
     * @param tool_gpio std::array<bool, 2> with the desired value of tool digital outputs 0 and 1.
     * @throws std::runtime_error if tool_gpio_enable is false, if called before initialize(), or if the
     * RTDE input recipe does not contain the tool digital output fields.
     */
    void set_tool_gpio(const std::array<bool, 2>& tool_gpio);

    void connect() override;
    void disconnect() override;

    void initialize() override;
    void deinitialize() override;
};
}  // namespace sas
