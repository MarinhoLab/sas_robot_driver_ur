/*
# Copyright (c) 2012-2026 Murilo Marques Marinho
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
*/

#include "driver_ur_joint_positions_manager.hpp"

void sas::URJointInformationManager::set_current_joint_positions(const urcl::vector6d_t& joint_positions)
{
    const std::scoped_lock lock(mutex_current_joint_positions_);
    if (!is_current_joint_position_valid())
        current_joint_position_valid_ = true;
    current_joint_positions_ = joint_positions;
}

urcl::vector6d_t sas::URJointInformationManager::get_current_joint_positions()
{
    const std::scoped_lock lock(mutex_current_joint_positions_);
    return current_joint_positions_;
}

void sas::URJointInformationManager::set_target_joint_positions(const urcl::vector6d_t& joint_positions)
{
    const std::scoped_lock lock(mutex_target_joint_positions_);
    if (!is_target_joint_position_valid())
        target_joint_position_valid_ = true;
    target_joint_positions_ = joint_positions;
}

urcl::vector6d_t sas::URJointInformationManager::get_target_joint_positions()
{
    const std::scoped_lock lock(mutex_target_joint_positions_);
    return target_joint_positions_;
}

void sas::URJointInformationManager::set_current_joint_velocities(const urcl::vector6d_t& joint_velocities)
{
    const std::scoped_lock lock(mutex_current_joint_velocities_);
    if (!is_current_joint_velocity_valid())
        current_joint_velocity_valid_ = true;
    current_joint_velocities_ = joint_velocities;
}

urcl::vector6d_t sas::URJointInformationManager::get_current_joint_velocities()
{
    const std::scoped_lock lock(mutex_current_joint_velocities_);
    return current_joint_velocities_;
}

void sas::URJointInformationManager::set_current_tcp_force(const urcl::vector6d_t& tcp_force)
{
    const std::scoped_lock lock(mutex_current_tcp_force_);
    if (!is_current_tcp_force_valid())
        current_tcp_force_valid_ = true;
    current_tcp_force_ = tcp_force;
}

urcl::vector6d_t sas::URJointInformationManager::get_current_tcp_force()
{
    const std::scoped_lock lock(mutex_current_tcp_force_);
    return current_tcp_force_;
}

void sas::URJointInformationManager::set_current_joint_torques(const urcl::vector6d_t& joint_torques)
{
    const std::scoped_lock lock(mutex_current_joint_torques_);
    if (!is_current_joint_torque_valid())
        current_joint_torque_valid_ = true;
    current_joint_torques_ = joint_torques;
}

urcl::vector6d_t sas::URJointInformationManager::get_current_joint_torques()
{
    const std::scoped_lock lock(mutex_current_joint_torques_);
    return current_joint_torques_;
}

void sas::URJointInformationManager::set_current_temperatures(const double& tool_temperature,
                                                              const urcl::vector6d_t& joint_temperatures)
{
    const std::scoped_lock lock(mutex_current_temperatures_);
    if (!are_current_temperatures_valid())
        current_temperatures_valid_ = true;
    current_tool_temperature_ = tool_temperature;
    current_joint_temperatures_ = joint_temperatures;
}

double sas::URJointInformationManager::get_current_tool_temperature()
{
    const std::scoped_lock lock(mutex_current_temperatures_);
    return current_tool_temperature_;
}

urcl::vector6d_t sas::URJointInformationManager::get_current_joint_temperatures()
{
    const std::scoped_lock lock(mutex_current_temperatures_);
    return current_joint_temperatures_;
}

void sas::URJointInformationManager::set_current_raw_ft_wrench(const urcl::vector6d_t& raw_ft_wrench)
{
    const std::scoped_lock lock(mutex_current_raw_ft_wrench_);
    if (!is_current_raw_ft_wrench_valid())
        current_raw_ft_wrench_valid_ = true;
    current_raw_ft_wrench_ = raw_ft_wrench;
}

urcl::vector6d_t sas::URJointInformationManager::get_current_raw_ft_wrench()
{
    const std::scoped_lock lock(mutex_current_raw_ft_wrench_);
    return current_raw_ft_wrench_;
}
