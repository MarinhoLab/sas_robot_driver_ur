/*
# Copyright (c) 2024 Murilo Marques Marinho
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
#include <ur_client_library/types.h>
#include <atomic>
#include <mutex>

namespace sas
{
// Each value is next to its flag and its mutex.
// NOLINTNEXTLINE(clang-analyzer-optin.performance.Padding)
class URJointInformationManager
{
private:
    std::atomic_bool current_joint_position_valid_{false};
    urcl::vector6d_t current_joint_positions_{};
    std::mutex mutex_current_joint_positions_;

    std::atomic_bool target_joint_position_valid_{false};
    urcl::vector6d_t target_joint_positions_{};
    std::mutex mutex_target_joint_positions_;

    std::atomic_bool current_joint_velocity_valid_{false};
    urcl::vector6d_t current_joint_velocities_{};
    std::mutex mutex_current_joint_velocities_;

    std::atomic_bool current_tcp_force_valid_{false};
    urcl::vector6d_t current_tcp_force_{};
    std::mutex mutex_current_tcp_force_;

    std::atomic_bool current_joint_torque_valid_{false};
    urcl::vector6d_t current_joint_torques_{};
    std::mutex mutex_current_joint_torques_;

    std::atomic_bool current_raw_ft_wrench_valid_{false};
    urcl::vector6d_t current_raw_ft_wrench_{};
    std::mutex mutex_current_raw_ft_wrench_;

    std::atomic_bool current_temperatures_valid_{false};
    double current_tool_temperature_{0.0};
    urcl::vector6d_t current_joint_temperatures_{};
    std::mutex mutex_current_temperatures_;

public:
    void set_current_joint_positions(const urcl::vector6d_t& joint_positions);
    urcl::vector6d_t get_current_joint_positions();

    void set_target_joint_positions(const urcl::vector6d_t& joint_positions);
    urcl::vector6d_t get_target_joint_positions();

    void set_current_joint_velocities(const urcl::vector6d_t& joint_velocities);
    urcl::vector6d_t get_current_joint_velocities();

    void set_current_tcp_force(const urcl::vector6d_t& tcp_force);
    urcl::vector6d_t get_current_tcp_force();

    void set_current_joint_torques(const urcl::vector6d_t& joint_torques);
    urcl::vector6d_t get_current_joint_torques();

    void set_current_raw_ft_wrench(const urcl::vector6d_t& raw_ft_wrench);
    urcl::vector6d_t get_current_raw_ft_wrench();

    void set_current_temperatures(const double& tool_temperature, const urcl::vector6d_t& joint_temperatures);
    double get_current_tool_temperature();
    urcl::vector6d_t get_current_joint_temperatures();

    bool is_current_joint_position_valid() { return current_joint_position_valid_; }

    bool is_target_joint_position_valid() { return target_joint_position_valid_; }

    bool is_current_joint_velocity_valid() { return current_joint_velocity_valid_; }

    bool is_current_tcp_force_valid() { return current_tcp_force_valid_; }

    bool is_current_joint_torque_valid() { return current_joint_torque_valid_; }
    bool are_current_temperatures_valid() { return current_temperatures_valid_; }
    bool is_current_raw_ft_wrench_valid() { return current_raw_ft_wrench_valid_; }
};
}  // namespace sas
