# Copyright (c) 2026 Murilo Marques Marinho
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
"""Tests of the node of the driver, from starting to stopping it, with a robot that only exists in the tests."""

import math
import re
import signal
import socket
import subprocess
import time
from pathlib import Path

import dqrobotics  # noqa: F401 The force and torque have its type
import pytest
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from fake_robot import (
    ADDRESS,
    DASHBOARD_PORT,
    MODE_SERVOJ,
    MODE_STOPPED,
    PRIMARY_PORT,
    RTDE_PORT,
    FakeRobot,
)

from sas_common import rclcpp_init, rclcpp_Node, rclcpp_shutdown, rclcpp_spin_some
from sas_force_sensor import ForceSensorClient
from sas_robot_driver import RobotDriverClient
from sas_robot_driver_ur import URTemperatureClient

TIMEOUT = 60.0  # The driver is ready within a second, but needs half a minute with the address sanitizer
PACKAGE = "sas_robot_driver_ur"
SHARE = Path(get_package_share_directory(PACKAGE))

POSITIONS = [0.1, -0.2, 0.3, -0.4, 0.5, -0.6]
VELOCITIES = [1.1, -1.2, 1.3, -1.4, 1.5, -1.6]


@pytest.fixture(scope="module")
def rclcpp_context():
    """Initialize the rclcpp context once for the whole module."""
    rclcpp_init()
    yield
    rclcpp_shutdown()


class Driver:
    """The node of the driver in its own process, and a node that listens to it."""

    def __init__(self, name, log, **parameters):
        parameters = {
            "ip": ADDRESS,
            "script_file": SHARE / "external_control.urscript",
            "output_recipe": SHARE / "rtde_output_recipe.txt",
            "input_recipe": SHARE / "rtde_input_recipe.txt",
            "calibration_checksum": "''",
            "joint_limits_min": "[-360.0, -90.0, -360.0, -360.0, -360.0, -720.0]",
            "joint_limits_max": "[360.0, 180.0, 360.0, 360.0, 360.0, 720.0]",
            "thread_sampling_time_sec": 0.002,
        } | parameters
        self.name = name
        self.log = log
        self.node = rclcpp_Node(f"{name}_test")
        command = [f"{get_package_prefix(PACKAGE)}/lib/{PACKAGE}/sas_robot_driver_ur_node",
                   "--ros-args", "-r", f"__node:={name}"]
        for parameter, value in parameters.items():
            command += ["-p", f"{parameter}:={value}"]
        with log.open("w") as output:
            self.process = subprocess.Popen(command, stdout=output, stderr=subprocess.STDOUT)

    def wait_until(self, predicate):
        deadline = time.monotonic() + TIMEOUT
        while not predicate():
            rclcpp_spin_some(self.node)
            if time.monotonic() > deadline or self.process.poll() is not None:
                pytest.fail(f"It did not happen. The driver said:\n{self.log.read_text()}")
            time.sleep(0.005)

    def stop(self):
        """Stop it with CTRL+C."""
        self.process.send_signal(signal.SIGINT)
        assert self.process.wait(TIMEOUT) == 0, self.log.read_text()


@pytest.fixture
def start_driver(rclcpp_context, tmp_path, request):
    """Provide a function that starts the driver, and stop what the test leaves behind."""
    drivers = []

    def start(**parameters):
        name = "".join(c if c.isalnum() else "_" for c in request.node.name)
        drivers.append(Driver(name, tmp_path / f"log_{len(drivers)}.txt", **parameters))
        return drivers[-1]

    yield start
    for driver in drivers:
        driver.process.kill()
        driver.process.wait()


def test_control(start_driver):
    with FakeRobot() as robot:
        robot.outputs = {"actual_q": POSITIONS, "actual_qd": VELOCITIES}
        driver = start_driver()
        client = RobotDriverClient(driver.node, driver.name)
        driver.wait_until(client.is_enabled)
        assert robot.dashboard_commands == ["stop", "power off", "power on", "brake release"]
        assert client.get_joint_positions().tolist() == POSITIONS
        assert client.get_joint_velocities().tolist() == VELOCITIES
        lower, upper = client.get_joint_limits()
        assert [math.degrees(x) for x in lower] == pytest.approx([-360, -90, -360, -360, -360, -720])
        assert [math.degrees(x) for x in upper] == pytest.approx([360, 180, 360, 360, 360, 720])

        # The robot must not move before there is a target
        time.sleep(0.5)
        assert robot.joint_commands == []

        for target in ([0.2, -0.3, 0.4, -0.5, 0.6, -0.7], [0.3, -0.4, 0.5, -0.6, 0.7, -0.8]):
            client.send_target_joint_positions(target)
            driver.wait_until(lambda target=target: robot.joint_commands[-1:] == [(MODE_SERVOJ, target)])

        driver.stop()
        assert robot.joint_commands[-1][0] == MODE_STOPPED
        assert robot.dashboard_commands[4:] == ["stop", "power off"]


def test_control_of_a_robot_that_is_on(start_driver):
    with FakeRobot(robot_mode="RUNNING") as robot:
        driver = start_driver(turn_robot_off_on_connect="false", turn_robot_off_on_disconnect="false")
        client = RobotDriverClient(driver.node, driver.name)
        driver.wait_until(client.is_enabled)
        driver.stop()
        assert robot.dashboard_commands == ["stop", "stop"]


def test_robot_does_not_run_the_program(start_driver):
    with FakeRobot(runs_program=False) as robot:
        driver = start_driver()
        client = RobotDriverClient(driver.node, driver.name)
        driver.process.wait(TIMEOUT)
        assert "The robot program did not connect" in driver.log.read_text()
        rclcpp_spin_some(driver.node)
        assert not client.is_enabled(), "The driver said that it is ready"
        assert robot.dashboard_commands[-2:] == ["stop", "power off"]


def test_program_is_stopped_on_the_robot(start_driver):
    with FakeRobot() as robot:
        driver = start_driver()
        client = RobotDriverClient(driver.node, driver.name)
        driver.wait_until(client.is_enabled)
        client.send_target_joint_positions(POSITIONS)
        driver.wait_until(lambda: robot.joint_commands)

        robot.stop_program()
        driver.process.wait(TIMEOUT)
        assert "Could not send joint command" in driver.log.read_text()
        assert robot.dashboard_commands[-2:] == ["stop", "power off"]


@pytest.mark.parametrize("port", [50001, 50002, 50003, 50004])
def test_port_in_use(start_driver, port):
    with FakeRobot() as robot, socket.create_server(("", port)):
        driver = start_driver()
        driver.wait_until(lambda: f"Port {port} is in use" in driver.log.read_text())
        time.sleep(0.5)
        driver.stop()
        assert f"Stopped while waiting for port {port}" in driver.log.read_text()
        assert robot.dashboard_commands == [], "The driver used the robot before it had its ports"


def test_port_becomes_free(start_driver):
    with FakeRobot() as robot, socket.create_server(("", 50003)) as other_program:
        driver = start_driver()
        client = RobotDriverClient(driver.node, driver.name)
        driver.wait_until(lambda: "Port 50003 is in use" in driver.log.read_text())
        assert robot.dashboard_commands == []

        other_program.close()
        driver.wait_until(client.is_enabled)
        driver.stop()


def test_second_driver_while_the_first_one_starts(start_driver):
    first = start_driver()
    first.wait_until(lambda: "Please check that the robot is booted" in first.log.read_text())
    second = start_driver()
    second.wait_until(lambda: "Another UR driver is starting" in second.log.read_text())
    second.stop()
    assert "Stopped while waiting for another UR driver" in second.log.read_text()

    # The first one is not affected. Once it runs, its ports keep a second one away
    with FakeRobot() as robot:
        client = RobotDriverClient(first.node, first.name)
        first.wait_until(client.is_enabled)
        commands = list(robot.dashboard_commands)
        third = start_driver()
        third.wait_until(lambda: "Port 50001 is in use" in third.log.read_text())
        third.stop()
        assert robot.dashboard_commands == commands, "The second driver used the robot"
        first.stop()


def test_stop_while_the_robot_does_not_turn_on(start_driver):
    with FakeRobot(slow_command="power on") as robot:
        driver = start_driver()
        driver.wait_until(lambda: robot.dashboard_commands[-2:] == ["power on"] * 2)
        driver.process.send_signal(signal.SIGINT)
        assert driver.process.wait(10) == 0, driver.log.read_text()
        assert "Stopped before turning the robot on" in driver.log.read_text()
        assert robot.dashboard_commands[-3:] == ["power on", "stop", "power off"]
        assert robot.program is None


def test_stop_while_the_dashboard_answers(start_driver):
    # The signal must not interrupt the connection, because then the robot can't be stopped and turned off any more
    with FakeRobot(slow_command="power on") as robot:
        driver = start_driver()
        driver.wait_until(lambda: robot.dashboard_commands[-1:] == ["power on"])
        robot.dashboard_delay = 0.2
        driver.wait_until(lambda: robot.dashboard_commands[-2:] == ["power on"] * 2)
        driver.process.send_signal(signal.SIGINT)
        assert driver.process.wait(20) == 0, driver.log.read_text()
        assert "Stopped before turning the robot on" in driver.log.read_text()
        assert robot.dashboard_commands[-3:] == ["power on", "stop", "power off"]


# The first step is "turning the robot on" again if this computer is so busy that the robot needs more than 1 s
@pytest.mark.parametrize("command, mode, next_step", [("power on", "IDLE", "(releasing the brakes|turning the robot on)"),
                                                      ("brake release", "RUNNING", "starting the program")],
                         ids=["power-on", "brake-release"])
def test_stop_while_the_robot_turns_on(start_driver, command, mode, next_step):
    with FakeRobot(slow_command=command) as robot:
        driver = start_driver()
        driver.wait_until(lambda: robot.dashboard_commands[-1:] == [command])
        driver.process.send_signal(signal.SIGINT)
        time.sleep(0.2)
        robot.robot_mode = mode
        assert driver.process.wait(TIMEOUT) == 0, driver.log.read_text()
        assert re.search(f"Stopped before {next_step}", driver.log.read_text())
        assert robot.dashboard_commands[-3:] == [command, "stop", "power off"]
        assert robot.program is None


@pytest.mark.parametrize("ip, monitoring_mode", [(ADDRESS, "false"), ("192.0.2.1", "true")],
                         ids=["refused", "unreachable-monitoring"])
def test_stop_while_there_is_no_robot(start_driver, ip, monitoring_mode):
    driver = start_driver(ip=ip, monitoring_mode=monitoring_mode)
    driver.wait_until(lambda: "Waiting to connect with robot" in driver.log.read_text())
    time.sleep(1)
    assert driver.process.poll() is None, driver.log.read_text()
    driver.stop()
    assert "Stopped while waiting for the RTDE server (port 30004) of the robot" in driver.log.read_text()


@pytest.mark.parametrize("port, server", [(RTDE_PORT, "RTDE server"), (PRIMARY_PORT, "primary interface"),
                                          (DASHBOARD_PORT, "dashboard server")])
def test_stop_while_a_server_of_the_robot_is_missing(start_driver, port, server):
    with FakeRobot() as robot:
        robot.close_port(port)
        driver = start_driver()
        driver.wait_until(lambda: f":{port}. Please check that the robot is booted" in driver.log.read_text())
        driver.stop()
        assert f"Stopped while waiting for the {server}" in driver.log.read_text()
        assert robot.dashboard_commands == [], "The driver used the robot before all of it was there"


def test_robot_that_is_turned_on_later(start_driver):
    driver = start_driver()
    client = RobotDriverClient(driver.node, driver.name)
    driver.wait_until(lambda: "Please check that the robot is booted" in driver.log.read_text())
    with FakeRobot():
        driver.wait_until(client.is_enabled)
        driver.stop()


@pytest.mark.parametrize("silent_ports", [{RTDE_PORT}, {RTDE_PORT, DASHBOARD_PORT}], ids=["state", "everything"])
def test_silent_robot(start_driver, silent_ports):
    """The driver ends instead of publishing an old state as the current one, even when it can't stop the robot."""
    with FakeRobot() as robot:
        driver = start_driver()
        client = RobotDriverClient(driver.node, driver.name)
        driver.wait_until(client.is_enabled)
        robot.silent_ports = silent_ports
        assert driver.process.wait(TIMEOUT) == 0, driver.log.read_text()
        assert "The robot has not sent its state for 1 s" in driver.log.read_text()
        if DASHBOARD_PORT not in silent_ports:
            assert robot.dashboard_commands[-2:] == ["stop", "power off"]


def test_robot_closes_the_connection(start_driver):
    with FakeRobot() as robot:
        driver = start_driver()
        client = RobotDriverClient(driver.node, driver.name)
        driver.wait_until(client.is_enabled)
        robot.close_port(RTDE_PORT)
        assert driver.process.wait(TIMEOUT) == 0
        assert driver.log.stat().st_size < 100_000, "The driver flooded its log"
        assert "The robot has not sent its state for 1 s" in driver.log.read_text()
        assert robot.dashboard_commands[-2:] == ["stop", "power off"]


def test_monitoring(start_driver):
    with FakeRobot() as robot:
        robot.outputs = {
            "actual_q": POSITIONS,
            "actual_qd": VELOCITIES,
            "actual_TCP_force": [1.0, 2.0, 3.0, 4.0, 5.0, 6.0],
            "ft_raw_wrench": [7.0, 8.0, 9.0, 10.0, 11.0, 12.0],
            "tool_temperature": 31.5,
            "joint_temperatures": [30.0, 31.0, 32.0, 33.0, 34.0, 35.0],
        }
        driver = start_driver(monitoring_mode="true", output_recipe=SHARE / "rtde_output_recipe_5_21.txt")
        client = RobotDriverClient(driver.node, driver.name)
        force = ForceSensorClient(driver.node, driver.name)
        raw_force = ForceSensorClient(driver.node, f"{driver.name}/raw")
        temperatures = URTemperatureClient(driver.node, driver.name)
        driver.wait_until(lambda: all(c.is_enabled() for c in (client, force, raw_force, temperatures)))

        assert client.get_joint_positions().tolist() == POSITIONS
        assert client.get_joint_velocities().tolist() == VELOCITIES
        assert force.get_force().vec3().tolist() == [1.0, 2.0, 3.0]
        assert force.get_torque().vec3().tolist() == [4.0, 5.0, 6.0]
        assert raw_force.get_force().vec3().tolist() == [7.0, 8.0, 9.0]
        assert raw_force.get_torque().vec3().tolist() == [10.0, 11.0, 12.0]
        assert temperatures.get_tool_temperature() == 31.5
        assert temperatures.get_joint_temperatures().tolist() == [30.0, 31.0, 32.0, 33.0, 34.0, 35.0]

        driver.stop()
        # The pendant keeps full control
        assert (robot.dashboard_commands, robot.program) == ([], None)


def test_zero_force_sensor(start_driver):
    with FakeRobot() as robot:
        driver = start_driver()
        force = ForceSensorClient(driver.node, driver.name)
        driver.wait_until(force.is_enabled)
        assert robot.script_commands == []
        force.send_zero_signal()
        driver.wait_until(lambda: robot.script_commands)
        assert robot.script_commands == [0]  # This is ZERO_FTSENSOR


def test_recipe_with_a_field_that_the_robot_does_not_know(start_driver, tmp_path):
    recipe = tmp_path / "recipe.txt"
    recipe.write_text((SHARE / "rtde_output_recipe.txt").read_text().rstrip("\n") + "\nactual_current_as_torque\n")
    with FakeRobot() as robot:
        driver = start_driver(output_recipe=recipe)
        driver.process.wait(TIMEOUT)
        assert "actual_current_as_torque" in driver.log.read_text()
        assert robot.program is None
