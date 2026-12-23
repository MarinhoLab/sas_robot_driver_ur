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
"""A UR robot at 127.0.0.1 for the tests of the driver. It speaks as much of the robot's protocols as the driver uses.

https://docs.universal-robots.com/tutorials/communication-protocol-tutorials/rtde-guide.html describes the RTDE
interface, which has the state of the robot.
"""

import re
import socket
import struct
import threading
import time

ADDRESS = "127.0.0.1"
DASHBOARD_PORT, PRIMARY_PORT, RTDE_PORT = 29999, 30001, 30004

MODE_STOPPED, MODE_SERVOJ = -2, 1

# The types of the fields in the recipes of this package
TYPES = {
    "DOUBLE": """timestamp speed_scaling target_speed_fraction standard_analog_input0 standard_analog_input1
                 standard_analog_output0 standard_analog_output1 tool_analog_input0 tool_analog_input1
                 tool_output_current tool_temperature speed_slider_fraction standard_analog_output_0
                 standard_analog_output_1""",
    "VECTOR6D": """actual_q actual_qd actual_TCP_force actual_TCP_pose actual_current tcp_offset joint_temperatures
                   ft_raw_wrench""",
    "UINT64": "actual_digital_input_bits actual_digital_output_bits",
    "UINT32": """runtime_state analog_io_types tool_mode tool_analog_input_types robot_status_bits safety_status_bits
                 speed_slider_mask""",
    "INT32": "tool_output_voltage robot_mode safety_mode",
    "UINT8": """standard_digital_output_mask standard_digital_output configurable_digital_output_mask
                configurable_digital_output tool_digital_output_mask tool_digital_output standard_analog_output_mask
                standard_analog_output_type""",
}
TYPE_OF = {name: kind for kind, names in TYPES.items() for name in names.split()}
FORMAT_OF = {"DOUBLE": "d", "VECTOR6D": "6d", "UINT64": "Q", "UINT32": "I", "INT32": "i", "UINT8": "B"}


class FakeRobot:
    """A robot that can be turned on and that runs the program of the driver.

    It keeps what the driver sent: the commands to the dashboard, the program, and what the program received.
    """

    def __init__(self, robot_mode="POWER_OFF", runs_program=True, slow_command=None):
        self.robot_mode = robot_mode
        self.slow_command = slow_command  # The robot answers it, but its mode stays the same until the test changes it
        self.runs_program = runs_program
        self.outputs = {}  # The state of the robot. What is not here is zero
        self.silent_ports = set()  # Their connections stay open, but the robot sends nothing
        self.dashboard_delay = 0.0  # Seconds until the dashboard answers

        self.dashboard_commands = []
        self.program = None
        self.joint_commands = []  # (mode, positions)
        self.script_commands = []

        self._stopping = threading.Event()
        self._sockets = []
        self._program_sockets = []
        for port, handler in ((DASHBOARD_PORT, self._dashboard), (PRIMARY_PORT, self._primary),
                              (RTDE_PORT, self._rtde)):
            server = socket.create_server((ADDRESS, port))
            self._sockets.append(server)
            self._start(self._serve, server, handler)

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self._stopping.set()
        _close(self._sockets)
        self.stop_program()

    def stop_program(self):
        """Stop the program, as the pendant can do."""
        _close(self._program_sockets)

    def close_port(self, port):
        """Close the connections of this port, and refuse new ones, as when the robot restarts."""
        _close([s for s in self._sockets if s.fileno() != -1 and s.getsockname()[1] == port])

    def _start(self, function, *args):
        def run():
            try:
                function(*args)
            except (OSError, struct.error):  # The other side is gone
                pass

        threading.Thread(target=run, daemon=True).start()

    def _serve(self, server, handler):
        while not self._stopping.is_set():
            connection, _ = server.accept()
            self._sockets.append(connection)
            self._start(handler, connection)

    # The dashboard turns the robot on and off

    def _dashboard(self, connection):
        connection.sendall(b"Connected: Universal Robots Dashboard Server\n")
        for line in connection.makefile("r"):
            if DASHBOARD_PORT in self.silent_ports:
                continue
            answer = self._answer(line.strip())
            time.sleep(self.dashboard_delay)
            connection.sendall((answer + "\n").encode())

    def _answer(self, command):
        if command == "PolyscopeVersion":
            return "URSoftware 5.21.0.1234567 (Jan 01 2025)"
        if command == "robotmode":
            return f"Robotmode: {self.robot_mode}"
        if command == "programState":
            return "STOPPED <unnamed>"
        self.dashboard_commands.append(command)
        answer, robot_mode = {
            "stop": ("Stopped", self.robot_mode),
            "power off": ("Powering off", "POWER_OFF"),
            "power on": ("Powering on", "IDLE"),
            "brake release": ("Brake releasing", "RUNNING"),
        }[command]
        if command != self.slow_command:
            self.robot_mode = robot_mode
        return answer

    # The primary interface receives the program

    def _primary(self, connection):
        configuration = bytes(440)  # The driver waits for it, but does not use what is in it
        state = struct.pack(">IB", 5 + len(configuration), 6) + configuration
        connection.sendall(struct.pack(">Ib", 5 + len(state), 16) + state)
        program = b""
        while not program.endswith(b"end\n\n"):
            received = connection.recv(65536)
            if not received:
                return
            program += received
        self.program = program.decode()
        if self.runs_program:
            self._run_program(self.program)

    def _run_program(self, program):
        """Do what the program does: connect with the driver, and follow its commands."""
        connections = {}
        for ip, port, name in re.findall(r'connect_socket_with_retry\("(.+?)", (\d+), "(\w+)"\)', program):
            connections[name] = socket.create_connection((ip, int(port)))
            self._program_sockets.append(connections[name])
        self._start(self._follow_script_commands, connections["script_command_socket"])

        mode = None
        while mode != MODE_STOPPED:
            _timeout, *positions, mode = struct.unpack(">8i", _receive(connections["reverse_socket"], 32))
            self.joint_commands.append((mode, [position / 1e6 for position in positions]))

    def _follow_script_commands(self, connection):
        while True:
            self.script_commands.append(struct.unpack(">28i", _receive(connection, 112))[0])

    # RTDE has the state of the robot

    def _rtde(self, connection):
        lock = threading.Lock()
        sending = threading.Event()
        recipe = []

        def send(kind, payload):
            if RTDE_PORT in self.silent_ports:
                return
            with lock:
                connection.sendall(struct.pack(">Hc", 3 + len(payload), kind) + payload)

        def send_state():
            while not self._stopping.is_set():
                if sending.is_set():
                    send(b"U", b"\x01" + b"".join(self._output(name) for name in recipe))
                time.sleep(0.002)

        self._start(send_state)
        while True:
            size, kind = struct.unpack(">Hc", _receive(connection, 3))
            payload = _receive(connection, size - 3)
            if kind == b"V":
                send(kind, bytes([struct.unpack(">H", payload)[0] <= 2]))
            elif kind == b"v":
                send(kind, struct.pack(">4I", 5, 21, 0, 0))
            elif kind in b"OI":
                names = (payload[8:] if kind == b"O" else payload).decode().split(",")
                if kind == b"O":
                    recipe[:] = names
                send(kind, b"\x01" + ",".join(TYPE_OF.get(name, "NOT_FOUND") for name in names).encode())
            elif kind == b"S":
                send(kind, b"\x01")
                sending.set()
            elif kind == b"P":
                sending.clear()
                send(kind, b"\x01")

    def _output(self, name):
        kind = FORMAT_OF[TYPE_OF[name]]
        if name == "timestamp":
            return struct.pack(">d", time.monotonic() + 100)  # The robot was turned on some time ago
        value = self.outputs.get(name, [0] * 6 if kind == "6d" else 0)
        return struct.pack(f">{kind}", *(value if kind == "6d" else [value]))


def _close(sockets):
    for s in sockets:
        try:
            s.shutdown(socket.SHUT_RDWR)
        except OSError:  # The other side was faster
            pass
        s.close()


def _receive(connection, size):
    """Receive exactly this number of bytes."""
    data = b""
    while len(data) < size:
        received = connection.recv(size - len(data))
        if not received:
            raise ConnectionError("The connection was closed")
        data += received
    return data
