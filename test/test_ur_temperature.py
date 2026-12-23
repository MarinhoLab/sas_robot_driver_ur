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
"""Round trip of the UR temperature server/client pair through the sas_robot_driver_ur bindings."""

import time

import numpy as np
import pytest

from sas_common import rclcpp_init, rclcpp_Node, rclcpp_shutdown, rclcpp_spin_some
from sas_robot_driver_ur import URTemperatureClient, URTemperatureServer

TIMEOUT = 15.0


@pytest.fixture(scope="module")
def rclcpp_context():
    """Initialize the rclcpp context once for the whole module."""
    try:
        rclcpp_init()
        initialized = True
    except RuntimeError:
        initialized = False
    yield
    if initialized:
        rclcpp_shutdown()


def test_ur_temperature_server_client_round_trip(rclcpp_context):
    server_node = rclcpp_Node("ur_temperature_server_node")
    client_node = rclcpp_Node("ur_temperature_client_node")
    prefix = "/test_ur_temperature"
    server = URTemperatureServer(server_node, prefix)
    client = URTemperatureClient(client_node, prefix)

    assert server.get_topic_prefix() == prefix
    assert client.get_topic_prefix() == prefix
    assert not client.is_enabled()
    with pytest.raises(RuntimeError):
        client.get_tool_temperature()
    with pytest.raises(RuntimeError):
        client.get_joint_temperatures()
    with pytest.raises(RuntimeError):
        client.get_time_since_last_reading()

    tool = 31.5
    joints = np.array([30.1, 32.2, 33.3, 34.4, 35.5, 36.6])

    deadline = time.monotonic() + TIMEOUT
    while time.monotonic() < deadline:
        server.send_temperatures(tool, joints)
        rclcpp_spin_some(server_node)
        rclcpp_spin_some(client_node)
        if client.is_enabled():
            break
        time.sleep(0.005)
    else:
        pytest.fail("temperatures did not arrive in time")

    assert client.get_tool_temperature() == pytest.approx(tool)
    assert np.asarray(client.get_joint_temperatures()).ravel() == pytest.approx(joints)

    # The reading just arrived; with the server silent the age keeps growing.
    age = client.get_time_since_last_reading()
    assert 0.0 <= age < 1.0
    time.sleep(0.2)
    assert client.get_time_since_last_reading() >= age + 0.15
