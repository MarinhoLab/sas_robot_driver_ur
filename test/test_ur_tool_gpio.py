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
"""Round trip of the UR tool GPIO server/client pair through the sas_robot_driver_ur bindings."""

import time

import pytest

from sas_common import rclcpp_init, rclcpp_Node, rclcpp_shutdown, rclcpp_spin_some
from sas_robot_driver_ur import URToolGPIOClient, URToolGPIOServer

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


def test_ur_tool_gpio_server_client_round_trip(rclcpp_context):
    server_node = rclcpp_Node("ur_tool_gpio_server_node")
    client_node = rclcpp_Node("ur_tool_gpio_client_node")
    prefix = "/test_ur_tool_gpio"
    server = URToolGPIOServer(server_node, prefix)
    client = URToolGPIOClient(client_node, prefix)

    assert server.get_topic_prefix() == prefix
    assert client.get_topic_prefix() == prefix
    assert not server.has_target_tool_gpio()
    with pytest.raises(RuntimeError):
        server.get_target_tool_gpio()

    tool_gpio = [True, False]

    deadline = time.monotonic() + TIMEOUT
    while time.monotonic() < deadline:
        client.send_tool_gpio(tool_gpio)
        rclcpp_spin_some(server_node)
        rclcpp_spin_some(client_node)
        if server.has_target_tool_gpio():
            break
        time.sleep(0.005)
    else:
        pytest.fail("tool GPIO command did not arrive in time")

    assert list(server.get_target_tool_gpio()) == tool_gpio
