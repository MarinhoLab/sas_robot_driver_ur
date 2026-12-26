//Heavily modified from examples/full_driver.cpp, see original license below.
//2024, Murilo M. Marinho, (www.murilomarinho.info)
// -- BEGIN LICENSE BLOCK ----------------------------------------------
// Copyright 2020 FZI Forschungszentrum Informatik
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
// -- END LICENSE BLOCK ------------------------------------------------

//----------------------------------------------------------------------
/*!\file
 * \author  Felix Exner mauch@fzi.de
 * \date    2020-08-06
 */
//----------------------------------------------------------------------

#include <chrono>
#include <iostream>
#include <memory>
#include <thread>

#include <cmath>
#include <ur_client_library/types.h>
#include <ur_client_library/ur/dashboard_client.h>
#include <ur_client_library/ur/ur_driver.h>

#include <marinholab/sas/core/sas_shutdown_signaler.hpp>

#include "driver_ur_joint_positions_manager.hpp"

// NOLINTNEXTLINE(google-build-using-namespace)
using namespace urcl;

// We need a callback function to register. See UrDriver's parameters for details.
void handleRobotProgramState(bool)
{
    // Print the text in green so we see it better
    //std::cout << "\033[1;32mProgram running: " << std::boolalpha << program_running << "\033[0m\n" << std::endl;
    //July 22nd 2024, verifying if this print is the reason why the robot loses realtime capabilities after being restarted.
}

int communication_thread_loop(const std::shared_ptr<UrDriver>& ur_driver,
                              const std::shared_ptr<sas::URJointInformationManager>& ur_joint_information_manager,
                              const std::shared_ptr<marinholab::sas::core::ShutdownSignaler>& shutdown_signaler)
{
    //Murilo: despite the many modifications, I've left the original comments from the example, hoping that they might be useful in the future.

    // Once RTDE communication is started, we have to make sure to read from the interface buffer, as
    // otherwise we will get pipeline overflows. Therefor, do this directly before starting your main
    // loop.
    ur_driver->startRTDECommunication();

    // The robot sends its state at least every 8 ms. After this time without it, the last state is too old to be used.
    const std::chrono::seconds state_timeout(1);
    std::chrono::steady_clock::time_point last_state_time = std::chrono::steady_clock::now();

    try
    {
        rtde_interface::DataPackage data_pkg(ur_driver->getRTDEOutputRecipe());
        while (!shutdown_signaler->should_shutdown())
        {
            // Read latest RTDE package. This will block for a hard-coded timeout (see UrDriver), so the
            // robot will effectively be in charge of setting the frequency of this loop.
            // In a real-world application this thread should be scheduled with real-time priority in order
            // to ensure that this is called in time.
            if (ur_driver->getDataPackage(data_pkg))
            {
                last_state_time = std::chrono::steady_clock::now();

                vector6d_t joint_positions;
                // Read current joint positions from robot data
                if (!data_pkg.getData("actual_q", joint_positions))
                {
                    // This throwing should never happen unless misconfigured
                    const std::string error_msg =
                        "Did not find 'actual_q' in data sent from robot. This should not happen!";
                    throw std::runtime_error(error_msg);
                }

                vector6d_t joint_velocities;
                // Read current joint velocities from robot data
                if (!data_pkg.getData("actual_qd", joint_velocities))
                {
                    // This throwing should never happen unless misconfigured
                    const std::string error_msg =
                        "Did not find 'actual_qd' in data sent from robot. This should not happen!";
                    throw std::runtime_error(error_msg);
                }

                vector6d_t tcp_force;
                // Read the generalized force/torque at the TCP, as estimated by the robot, from robot data.
                // This is a 6d vector in the shape [Fx, Fy, Fz, Mx, My, Mz], given in the base frame.
                if (!data_pkg.getData("actual_TCP_force", tcp_force))
                {
                    // This throwing should never happen unless misconfigured
                    const std::string error_msg =
                        "Did not find 'actual_TCP_force' in data sent from robot. This should not happen!";
                    throw std::runtime_error(error_msg);
                }

                // Store in the thread-safe object. The positions are the last ones, because the driver is ready as
                // soon as it has them.
                ur_joint_information_manager->set_current_joint_velocities(joint_velocities);
                ur_joint_information_manager->set_current_tcp_force(tcp_force);
                ur_joint_information_manager->set_current_joint_positions(joint_positions);

                // Controller-estimated joint torques. Optional on purpose: robots whose firmware
                // predates the field (or whose output recipe lacks it) never deliver it, and the
                // driver leaves the torques invalid instead of killing the loop.
                vector6d_t joint_torques;
                if (data_pkg.getData("actual_current_as_torque", joint_torques))
                {
                    ur_joint_information_manager->set_current_joint_torques(joint_torques);
                }

                // The flange F/T sensor's raw reading (RTDE ft_raw_wrench: [Fx, Fy, Fz, Mx, My, Mz],
                // before the controller's payload compensation and zero). Optional, as the torques.
                vector6d_t raw_ft_wrench;
                if (data_pkg.getData("ft_raw_wrench", raw_ft_wrench))
                {
                    ur_joint_information_manager->set_current_raw_ft_wrench(raw_ft_wrench);
                }

                // Temperatures (degrees Celsius) of the tool flange, where the e-Series
                // force/torque sensor sits, and of the six joints. Optional, as the torques:
                // an output recipe without them leaves the temperatures invalid.
                double tool_temperature = NAN;
                vector6d_t joint_temperatures;
                if (data_pkg.getData("tool_temperature", tool_temperature) &&
                    data_pkg.getData("joint_temperatures", joint_temperatures))
                {
                    ur_joint_information_manager->set_current_temperatures(tool_temperature, joint_temperatures);
                }

                // Murilo: We should be sure that valid joint positions are available in the buffer.
                if (ur_joint_information_manager->is_target_joint_position_valid())
                {
                    // Setting the RobotReceiveTimeout time is for example purposes only. This will make the example running more
                    // reliable on non-realtime systems. Use with caution in productive applications.
                    // Murilo: This will run on a realtime system, so I've removed it, i.e., it defaults to 20ms
                    // The target joint positions is obtained from the thread-safe object
                    const bool ret = ur_driver->writeJointCommand(
                        ur_joint_information_manager->get_target_joint_positions(), comm::ControlMode::MODE_SERVOJ);
                    if (!ret)
                    {
                        const std::string error_msg = "Could not send joint command. Is the robot in remote control?";
                        throw std::runtime_error(error_msg);
                    }
                }
            }
            else
            {
                URCL_LOG_WARN("Could not get fresh data package from robot");
                if (std::chrono::steady_clock::now() - last_state_time > state_timeout)
                    throw std::runtime_error("The robot has not sent its state for " +
                                             std::to_string(state_timeout.count()) + " s. Stopping the driver.");
                // While the connection is closed, getDataPackage() does not wait
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
        }
    }
    catch (const std::exception& e)
    {
        //Murilo: Break loops in case of exceptions.
        std::cout << e.what() << std::endl;
        shutdown_signaler->shutdown();
    }

    ur_driver->stopControl();
    return 0;
}
