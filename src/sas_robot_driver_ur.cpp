/*
# Copyright (c) 2016-2024 Murilo Marques Marinho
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
#   Based on sas_robot_driver_kuka.cpp
#
# ################################################################*/

#include "sas_robot_driver_ur/sas_robot_driver_ur.hpp"
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <functional>
#include <future>
#include <iostream>
#include <memory>
#include <system_error>
#include <thread>
#include <vector>

#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <ur_client_library/comm/tcp_socket.h>
#include <ur_client_library/primary/package_header.h>
#include <ur_client_library/rtde/rtde_client.h>
#include <ur_client_library/ur/dashboard_client.h>
#include <ur_client_library/ur/ur_driver.h>

#include <sas_core/eigen3_std_conversions.hpp>

#include "driver_ur_joint_positions_manager.hpp"
#include "driver_ur.hpp"

namespace sas
{

namespace
{
// URCL's commandRobotMode() hands back the bare mode name (e.g. "POWER_OFF" on the X
// dashboard's JSON "mode" field, or the capture group of the G5 "Robotmode: ..." reply);
// older builds returned the raw dashboard line. Normalise so comparisons match both.
std::string robot_mode_name(const std::string& robot_mode)
{
    const std::string prefix = "Robotmode: ";
    if (robot_mode.rfind(prefix, 0) == 0)
        return robot_mode.substr(prefix.size());
    return robot_mode;
}

/**
 * @brief Keeps ports free until the Universal Robots library listens on them.
 *
 * Linux also gives these ports to outgoing connections, even to those from this driver to the robot. The library would
 * then wait for its own port forever, with the robot already on. Linux never does that with a port that a socket is
 * bound to, and the library can still listen on it, because both sockets use SO_REUSEADDR.
 *
 * For the same reason, two drivers can reserve the same ports as long as none of them listens. The lock prevents that.
 */
class ReservedPorts
{
public:
    ReservedPorts() = default;
    ReservedPorts(const ReservedPorts&) = delete;
    ReservedPorts& operator=(const ReservedPorts&) = delete;

    ~ReservedPorts()
    {
        for (const int s : sockets_)
            ::close(s);
    }

    /// Returns false if another driver on this computer has the lock, because it is still starting.
    bool try_to_lock()
    {
        // The zero in front of the name makes it an abstract socket. Like the ports, it belongs to the network and not
        // to the file system, so containers with `network_mode: host` share it, and it is gone when the driver ends.
        const std::string name = "sas_robot_driver_ur";
        sockaddr_un address{};
        address.sun_family = AF_UNIX;
        name.copy(address.sun_path + 1, name.size());
        return try_to_bind(::socket(AF_UNIX, SOCK_STREAM, 0), reinterpret_cast<const sockaddr*>(&address),
                           static_cast<socklen_t>(offsetof(sockaddr_un, sun_path) + 1 + name.size()),
                           "the lock of the driver");
    }

    /// Returns false if the port is in use.
    bool try_to_reserve(const uint32_t port)
    {
        const int s = ::socket(AF_INET, SOCK_STREAM, 0);
        const int enabled = 1;
        ::setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &enabled, sizeof(enabled));

        sockaddr_in address{};
        address.sin_family = AF_INET;
        address.sin_addr.s_addr = htonl(INADDR_ANY);
        address.sin_port = htons(static_cast<uint16_t>(port));
        return try_to_bind(s, reinterpret_cast<const sockaddr*>(&address), sizeof(address),
                           "port " + std::to_string(port));
    }

private:
    bool try_to_bind(const int s, const sockaddr* address, const socklen_t size, const std::string& what)
    {
        if (::bind(s, address, size) == 0)
        {
            sockets_.push_back(s);
            return true;
        }

        const int error = errno;
        ::close(s);
        if (error != EADDRINUSE)
            throw std::system_error(error, std::generic_category(), "Could not reserve " + what);
        return false;
    }

    std::vector<int> sockets_;
};

/**
 * @brief Reserve the ports that the robot connects to. Wait if one of them is in use, or if another driver is starting.
 * @throws std::runtime_error if that does not change, or if a shutdown is requested.
 */
std::unique_ptr<ReservedPorts> reserve_ports(
    const std::shared_ptr<marinholab::sas::core::ShutdownSignaler>& shutdown_signaler)
{
    const std::chrono::seconds timeout(65);  // Linux frees the port of a closed connection after a minute
    const std::chrono::steady_clock::time_point deadline = std::chrono::steady_clock::now() + timeout;

    const urcl::UrDriverConfiguration defaults{};
    auto reserved_ports = std::make_unique<ReservedPorts>();

    // NOLINTNEXTLINE(bugprone-easily-swappable-parameters)
    const auto wait_until = [&](const std::function<bool()>& try_to_get, const std::string& message,
                                const std::string& what, const std::string& error)
    {
        if (try_to_get())
            return;
        std::cout << message << " Waiting for up to " << timeout.count() << " s..." << std::endl;
        while (!try_to_get())
        {
            if (shutdown_signaler->should_shutdown())
                throw std::runtime_error("Stopped while waiting for " + what);
            if (std::chrono::steady_clock::now() > deadline)
                throw std::runtime_error(error + " after " + std::to_string(timeout.count()) + " s");
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    };

    wait_until([&]() { return reserved_ports->try_to_lock(); },
               "Another UR driver is starting on this computer, and only one can run at a time.", "another UR driver",
               "Another UR driver on this computer is still starting");
    for (const uint32_t port :
         {defaults.reverse_port, defaults.script_sender_port, defaults.trajectory_port, defaults.script_command_port})
    {
        const std::string number = std::to_string(port);
        wait_until([&]() { return reserved_ports->try_to_reserve(port); },
                   "Port " + number +
                       " is in use. Is another driver running on this computer? 'sudo ss -tanp' shows which program "
                       "uses it.",
                   "port " + number, "Port " + number + " is still in use");
    }
    return reserved_ports;
}

/**
 * @brief Run a connect() of the Universal Robots library, which waits for the robot forever, until a shutdown is
 * requested.
 * @param connect Returns true when it is connected.
 * @param disconnect Ends a connect() that runs in another thread.
 * @param shutdown_signaler Says when to stop.
 * @param server What the robot should offer, for the error message.
 * @throws std::runtime_error if there is no connection, or if a shutdown is requested.
 */
void connect_unless_stopped(const std::function<bool()>& connect, const std::function<void()>& disconnect,
                            const std::shared_ptr<marinholab::sas::core::ShutdownSignaler>& shutdown_signaler,
                            const std::string& server)
{
    std::future<bool> connected = std::async(std::launch::async, connect);
    while (connected.wait_for(std::chrono::milliseconds(100)) != std::future_status::ready)
    {
        // Repeated, because connect() forgets a disconnect() that came before it
        if (shutdown_signaler->should_shutdown())
            disconnect();
    }
    if (connected.get())
        return;
    if (shutdown_signaler->should_shutdown())
        throw std::runtime_error("Stopped while waiting for the " + server + " of the robot");
    throw std::runtime_error("Could not connect to the " + server + " of the robot");
}

/**
 * @brief Wait until the robot accepts connections to a port.
 *
 * For the ports that the constructor of urcl::UrDriver connects to: nothing can stop it while it waits.
 */
void wait_for_port(const std::string& ip, const int port,
                   const std::shared_ptr<marinholab::sas::core::ShutdownSignaler>& shutdown_signaler,
                   const std::string& server)
{
    urcl::comm::TCPSocket socket;
    socket.setConnectTimeout(std::chrono::seconds(3));
    connect_unless_stopped([&]() { return socket.connect(ip, port); }, [&]() { socket.disconnect(); },
                           shutdown_signaler, server + " (port " + std::to_string(port) + ")");
}

/// Throws std::runtime_error if a shutdown is requested, so that CTRL+C prevents the next step.
void throw_if_stopped(const std::shared_ptr<marinholab::sas::core::ShutdownSignaler>& shutdown_signaler,
                      const std::string& next_step)
{
    if (shutdown_signaler->should_shutdown())
        throw std::runtime_error("Stopped before " + next_step);
}
}  // namespace

class RobotDriverUR::Impl
{
public:
    std::shared_ptr<urcl::UrDriver> ur_driver_;
    std::unique_ptr<urcl::DashboardClient> dashboard_client_;
    std::shared_ptr<sas::URJointInformationManager> ur_joint_information_manager_;
    std::unique_ptr<ReservedPorts> reserved_ports_;  // Until ur_driver_ listens on them

    Impl() = default;
};

RobotDriverUR::RobotDriverUR(const RobotDriverURConfiguration& configuration,
                             const std::shared_ptr<marinholab::sas::core::ShutdownSignaler>& shutdown_signaler)
    : RobotDriver(shutdown_signaler), configuration_(configuration)
{
    impl_ = std::make_unique<RobotDriverUR::Impl>();
    impl_->reserved_ports_ = reserve_ports(shutdown_signaler);
    impl_->dashboard_client_ = std::make_unique<urcl::DashboardClient>(configuration_.ip);
    impl_->ur_joint_information_manager_ = std::make_shared<sas::URJointInformationManager>();
    joint_limits_ = configuration.joint_limits;
}

RobotDriverUR::~RobotDriverUR() = default;

Eigen::VectorXd RobotDriverUR::get_joint_positions()
{
    //The UR libraries use std::array and it's more efficient to keep conversion functions out of the realtime loop, hence, here.
    auto std_array = impl_->ur_joint_information_manager_->get_current_joint_positions();
    const std::vector<double> std_vector(std_array.begin(), std_array.end());
    return sas::std_vector_double_to_vectorxd(std_vector);
}

void RobotDriverUR::set_target_joint_positions(const Eigen::VectorXd& desired_joint_positions_rad)
{
    if (desired_joint_positions_rad.size() != 6)
        throw std::runtime_error("Incorrect vector size in RobotDriverUR::set_target_joint_positions");

    const urcl::vector6d_t std_array{
        desired_joint_positions_rad(0), desired_joint_positions_rad(1), desired_joint_positions_rad(2),
        desired_joint_positions_rad(3), desired_joint_positions_rad(4), desired_joint_positions_rad(5),
    };
    impl_->ur_joint_information_manager_->set_target_joint_positions(std_array);
}

Eigen::VectorXd RobotDriverUR::get_joint_velocities()
{
    auto std_array = impl_->ur_joint_information_manager_->get_current_joint_velocities();
    const std::vector<double> std_vector(std_array.begin(), std_array.end());
    return sas::std_vector_double_to_vectorxd(std_vector);
}

Eigen::VectorXd RobotDriverUR::get_joint_torques()
{
    if (!impl_->ur_joint_information_manager_->is_current_joint_torque_valid())
        throw std::runtime_error(
            "No joint torques received yet. Is 'actual_current_as_torque' in the RTDE output recipe and the robot "
            "firmware recent enough to provide it?");
    auto std_array = impl_->ur_joint_information_manager_->get_current_joint_torques();
    const std::vector<double> std_vector(std_array.begin(), std_array.end());
    return sas::std_vector_double_to_vectorxd(std_vector);
}

bool RobotDriverUR::has_raw_ft_wrench() const
{
    return impl_->ur_joint_information_manager_->is_current_raw_ft_wrench_valid();
}

Eigen::VectorXd RobotDriverUR::get_raw_ft_force() const
{
    if (!has_raw_ft_wrench())
        throw std::runtime_error("No raw F/T reading received yet. Is 'ft_raw_wrench' in the RTDE output recipe?");
    auto std_array = impl_->ur_joint_information_manager_->get_current_raw_ft_wrench();
    const std::vector<double> std_vector(std_array.begin(), std_array.begin() + 3);
    return sas::std_vector_double_to_vectorxd(std_vector);
}

Eigen::VectorXd RobotDriverUR::get_raw_ft_torque() const
{
    if (!has_raw_ft_wrench())
        throw std::runtime_error("No raw F/T reading received yet. Is 'ft_raw_wrench' in the RTDE output recipe?");
    auto std_array = impl_->ur_joint_information_manager_->get_current_raw_ft_wrench();
    const std::vector<double> std_vector(std_array.begin() + 3, std_array.end());
    return sas::std_vector_double_to_vectorxd(std_vector);
}

bool RobotDriverUR::has_temperatures() const
{
    return impl_->ur_joint_information_manager_->are_current_temperatures_valid();
}

double RobotDriverUR::get_tool_temperature() const
{
    if (!has_temperatures())
        throw std::runtime_error(
            "No temperatures received yet. Are 'tool_temperature' and 'joint_temperatures' in the RTDE output recipe?");
    return impl_->ur_joint_information_manager_->get_current_tool_temperature();
}

Eigen::VectorXd RobotDriverUR::get_joint_temperatures() const
{
    if (!has_temperatures())
        throw std::runtime_error(
            "No temperatures received yet. Are 'tool_temperature' and 'joint_temperatures' in the RTDE output recipe?");
    auto std_array = impl_->ur_joint_information_manager_->get_current_joint_temperatures();
    const std::vector<double> std_vector(std_array.begin(), std_array.end());
    return sas::std_vector_double_to_vectorxd(std_vector);
}

Eigen::VectorXd RobotDriverUR::get_tcp_force()
{
    //The UR libraries use std::array and it's more efficient to keep conversion functions out of the realtime loop, hence, here.
    auto std_array = impl_->ur_joint_information_manager_->get_current_tcp_force();
    const std::vector<double> std_vector(std_array.begin(), std_array.begin() + 3);
    return sas::std_vector_double_to_vectorxd(std_vector);
}

Eigen::VectorXd RobotDriverUR::get_tcp_torque()
{
    auto std_array = impl_->ur_joint_information_manager_->get_current_tcp_force();
    const std::vector<double> std_vector(std_array.begin() + 3, std_array.end());
    return sas::std_vector_double_to_vectorxd(std_vector);
}

bool RobotDriverUR::zero_ft_sensor()
{
    if (configuration_.monitoring_mode)
    {
        std::cout << "zero_ft_sensor: refused in monitoring mode (no external control program)." << std::endl;
        return false;
    }
    if (!impl_->ur_driver_)
    {
        std::cout << "zero_ft_sensor: refused, the driver is not initialized." << std::endl;
        return false;
    }
    const bool sent = impl_->ur_driver_->zeroFTSensor();
    std::cout << (sent ? "zero_ft_sensor: zero_ftsensor() sent." : "zero_ft_sensor: zero_ftsensor() was NOT sent.")
              << std::endl;
    return sent;
}

void RobotDriverUR::connect()
{
    // Before the dashboard, so that a driver that is stopped here has not sent the robot any command
    wait_for_port(configuration_.ip, UR_RTDE_PORT, shutdown_signaler_, "RTDE server");
    wait_for_port(configuration_.ip, urcl::primary_interface::UR_PRIMARY_PORT, shutdown_signaler_, "primary interface");

    if (configuration_.monitoring_mode)
    {
        std::cout << "Monitoring mode: skipping dashboard connection, stop and power off commands." << std::endl;
        return;
    }

    // Making the robot ready for the program by:
    // Connect the the robot Dashboard
    connect_unless_stopped([this]() { return impl_->dashboard_client_->connect(); }, [this]()
                           { impl_->dashboard_client_->disconnect(); }, shutdown_signaler_, "dashboard server");

    // Stop program, if there is one running
    if (!impl_->dashboard_client_->commandStop())
        throw std::runtime_error("Could not send stop program command");

    // Power it off
    if (configuration_.turn_robot_off_on_connect)
    {
        if (!impl_->dashboard_client_->commandPowerOff())
            throw std::runtime_error("Could not send Power off command");
    }
}

void RobotDriverUR::initialize()
{
    if (configuration_.monitoring_mode)
    {
        // Feedback only: the pendant owns power, brakes and program state.
        // Non-headless so the external control program is never started.
        std::cout << "Monitoring mode: skipping robot mode check, power on and brake release." << std::endl;
    }
    else
    {
        std::string current_robot_mode = std::string("NONE");
        if (!impl_->dashboard_client_->commandRobotMode(current_robot_mode))
            throw std::runtime_error("Could not get robot mode");
        current_robot_mode = robot_mode_name(current_robot_mode);
        std::cout << "Current robot mode: " << current_robot_mode << std::endl;

        // Power it on
        if (current_robot_mode == "POWER_OFF")
        {
            std::cout << "Powering robot on..." << std::endl;
            // The brake release below (gated on IDLE) and the control program need a powered arm: a program that
            // starts on an unpowered one never connects back over the reverse socket. The controller needs about a
            // second to energize, so repeat the command until it reports a ready mode. commandPowerOn() does the
            // same, but nothing can stop it for up to 5 minutes.
            const std::chrono::steady_clock::time_point deadline =
                std::chrono::steady_clock::now() + std::chrono::minutes(5);
            // NOLINTNEXTLINE(cppcoreguidelines-avoid-do-while): the command goes out before the first check.
            do
            {
                throw_if_stopped(shutdown_signaler_, "turning the robot on");
                if (std::chrono::steady_clock::now() > deadline)
                    throw std::runtime_error(
                        "The robot did not power on within 5 minutes "
                        "(is the pendant emergency stop pressed?)");
                impl_->dashboard_client_->sendRequestString("power on", "Powering on");  // Throws if it is refused
            } while (!impl_->dashboard_client_->waitForReply("robotmode", "Robotmode: (IDLE|RUNNING)",
                                                             std::chrono::seconds(1)));
        }

        // Get the mode once more
        impl_->dashboard_client_->commandRobotMode(current_robot_mode);
        current_robot_mode = robot_mode_name(current_robot_mode);
        std::cout << "Current robot mode: " << current_robot_mode << std::endl;

        // Release the brakes
        if (current_robot_mode == "IDLE")
        {
            throw_if_stopped(shutdown_signaler_, "releasing the brakes");
            std::cout << "Releasing brakes..." << std::endl;
            if (!impl_->dashboard_client_->commandBrakeRelease())
                throw std::runtime_error("Could not send BrakeRelease command");
        }
    }

    // Now the robot is ready to receive a program
    std::unique_ptr<urcl::ToolCommSetup> tool_comm_setup;
    const bool HEADLESS = !configuration_.monitoring_mode;

    urcl::UrDriverConfiguration ur_driver_config;
    ur_driver_config.robot_ip = configuration_.ip;
    ur_driver_config.script_file = configuration_.script_file;
    ur_driver_config.output_recipe_file = configuration_.output_recipe;
    ur_driver_config.input_recipe_file = configuration_.input_recipe;
    ur_driver_config.handle_program_state = &handleRobotProgramState;
    ur_driver_config.headless_mode = HEADLESS;
    ur_driver_config.tool_comm_setup = std::move(tool_comm_setup);
    ur_driver_config.calibration_checksum = configuration_.calibration_checksum;

    throw_if_stopped(shutdown_signaler_, "starting the program on the robot");
    impl_->ur_driver_ = std::make_shared<urcl::UrDriver>(ur_driver_config);
    impl_->reserved_ports_.reset();

    fri_thread_ = std::thread(communication_thread_loop, impl_->ur_driver_, impl_->ur_joint_information_manager_,
                              shutdown_signaler_);

    // We need meaningful information to be obtained from the robot before moving on.
    // In addition, we guarantee that this doesn't lock us with the shutdown signal.
    while (!shutdown_signaler_->should_shutdown() &&
           !impl_->ur_joint_information_manager_->is_current_joint_position_valid())
    {
        std::cout << "Waiting for valid joint configuration..." << std::endl;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    // If controlling the robot, we need to explicitly wait for the reverse interface.
    // Joint data arrives over RTDE before joint commands can be sent since ur_client_library 2.8.0
    if (!configuration_.monitoring_mode)
        wait_for_reverse_interface_connection();
}

void RobotDriverUR::wait_for_reverse_interface_connection()
{
    const std::chrono::seconds connection_timeout(10);
    const std::chrono::milliseconds poll_period(10);
    const std::chrono::steady_clock::time_point deadline = std::chrono::steady_clock::now() + connection_timeout;

    std::cout << "Waiting for the robot program to connect to the reverse interface..." << std::endl;
    while (!impl_->ur_driver_->isReverseInterfaceConnected())
    {
        if (shutdown_signaler_->should_shutdown())
            return;

        const bool is_past_deadline = std::chrono::steady_clock::now() > deadline;
        if (is_past_deadline)
            throw std::runtime_error("The robot program did not connect to the reverse interface within " +
                                     std::to_string(connection_timeout.count()) +
                                     " s (is the robot in remote control, and can it reach this computer on ports "
                                     "50001, 50003 and 50004?)");

        std::this_thread::sleep_for(poll_period);
    }
    std::cout << "Robot program connected to the reverse interface." << std::endl;
}

/**
 * @brief RobotDriverUR::deinitialize.
 * For safety reasons, this does not throw exceptions.
 */
void RobotDriverUR::deinitialize()
{
    if (!configuration_.monitoring_mode)
    {
        // Stop program, if there is one running
        try
        {
            impl_->dashboard_client_->commandStop();
        }
        catch (const std::exception& e)
        {
            std::cout << "Could not stop the program on the robot: " << e.what() << std::endl;
        }
        // Power it off
        if (configuration_.turn_robot_off_on_disconnect)
        {
            try
            {
                impl_->dashboard_client_->commandPowerOff();
            }
            catch (const std::exception& e)
            {
                std::cout << "Could not turn the robot off: " << e.what() << std::endl;
            }
        }
    }

    //To force the thread to shutdown if it hasn't already done so
    shutdown_signaler_->shutdown();

    if (fri_thread_.joinable())
        fri_thread_.join();
}

void RobotDriverUR::disconnect()
{
    //Disconnect
    impl_->dashboard_client_->disconnect();
}

}  // namespace sas
