# sas_robot_driver_ur

> [!TIP]
> More information about the SmartArmStack is available in https://smartarmstack.github.io/.

> [!IMPORTANT]
> Do not clone this repository directly. See https://github.com/MarinhoLab/sas_ur_control_template

## ROS 2 Nodes & Parameters

### Node: `sas_robot_driver_ur_node`

| Property | Value |
|---|---|
| **Executable** | `sas_robot_driver_ur_node` |
| **ROS node name** | `sas_robot_driver_ur` |
| **Description** | Main driver node for the UR robot. Reads all parameters, instantiates `RobotDriverUR` (RTDE interface to the robot), `ForceSensorServer` (publishes TCP force/torque on `<name>/get/wrench`, base frame; a `sas::ForceSensorClient::send_zero_signal()` on `<name>/set/zero_signal` zeroes the e-Series embedded estimate with URScript `zero_ftsensor()` - send it only with the tool at rest, never in `monitoring_mode`), and `RobotDriverROS` (runs the control loop). |

#### Parameters

| Parameter | Type | Mandatory / Optional | Default | Purpose |
|---|---|---|---|---|
| `ip` | string | **Mandatory** | none — must be provided | IP address of the UR robot controller |
| `script_file` | string | **Mandatory** | none — must be provided | Path to the URScript external-control program uploaded to the robot (e.g. `external_control.urscript`) |
| `output_recipe` | string | **Mandatory** | none — must be provided | RTDE output recipe (e.g. `rtde_output_recipe.txt`, the vendor's; `rtde_output_recipe_5_21.txt` adds the temperatures and the raw F/T wrench, see below) |
| `input_recipe` | string | **Mandatory** | none — must be provided | RTDE input recipe (e.g. `rtde_input_recipe.txt`) |
| `calibration_checksum` | string | **Mandatory** | none — must be provided | Calibration checksum for the RTDE handshake; must match the robot's (e.g. `calib_12788084448423163542`) |
| `joint_limits_min` | array of 6 doubles (degrees) | **Mandatory** | none — must be provided | Minimum joint limits; converted from deg → rad internally |
| `joint_limits_max` | array of 6 doubles (degrees) | **Mandatory** | none — must be provided | Maximum joint limits; converted from deg → rad internally |
| `thread_sampling_time_sec` | double | **Mandatory** | none — must be provided | Sampling period of the robot control-loop thread (e.g. `0.002` s = 500 Hz) |
| `turn_robot_off_on_connect` | bool | Optional | `true` | Whether to power the robot off when connecting |
| `turn_robot_off_on_disconnect` | bool | Optional | `true` | Whether to power the robot off on disconnect |
| `monitoring_mode` | bool | Optional | `false` | Feedback-only teaching mode: no dashboard commands at all (no program stop, no power on/off, no brake release) and the external control program is not started, so the teach pendant keeps full control (e.g. free-drive). Joint feedback keeps streaming from RTDE, which serves even in `POWER_OFF` |

**How mandatory/optional is determined in code:**
- **Mandatory** params are read with `sas::get_ros_parameter(...)` — if missing, the node throws and fails to start.
- **Optional** params are read with `sas::get_ros_optional_parameter(..., <default>)` — they carry in-code defaults.

#### Ports

The robot connects to this computer on ports 50001 to 50004, so a firewall must allow that. The driver reserves these
ports before it contacts the robot. If one of them is in use, or if another UR driver is starting on this computer, it
says so, waits for up to 65 s, and then stops with an error. So only one UR driver can run on a computer.

#### Waiting for the robot

If the robot can't be reached, the driver waits for it and says so every 10 s. It sends the robot no command before the
RTDE server (port 30004), the primary interface (port 30001) and, without `monitoring_mode`, the dashboard server
(port 29999) all accept connections. CTRL+C stops the driver also while it waits.

CTRL+C while the robot turns on also stops the driver: it does not release the brakes after that, and does not start the
program on the robot. If the brakes are already being released, the driver first waits for that, for up to 30 s.

#### Lost connection

If the robot sends no state for 1 s, for example because the network is down, the driver stops with an error. This is
also so with `monitoring_mode`. Until then, it publishes the last state.

#### RTDE output recipes

Both are installed in `share/sas_robot_driver_ur/`:

| file | for |
|---|---|
| `rtde_output_recipe.txt` | a verbatim copy of the vendor's (`Universal_Robots_Client_Library/examples/resources/rtde_output_recipe.txt`; the submodule is not deployed with the package, and CMake warns if the two differ) |
| `rtde_output_recipe_5_21.txt` | the vendor's fields plus `joint_temperatures` and `ft_raw_wrench`, tested against URControl 5.21 (the suffix is the version it was tested on: a controller refuses a recipe with any field it does not know) |

`actual_current_as_torque`, `ft_raw_wrench`, `tool_temperature` and `joint_temperatures` are
optional to the driver: a recipe without them leaves the matching readings unavailable
(and unpublished) instead of stopping the driver. The vendor's recipe has no
`actual_current_as_torque`, so the joint torques are published only with a recipe that adds
it (URControl 5.21 rejects it).

#### Published by the node besides the robot driver interface

| topics (`<name>` = the node's prefix) | read with | content |
|---|---|---|
| `<name>/get/wrench`, `<name>/set/zero_signal` | `sas::ForceSensorClient(node, "<name>")` | TCP force/torque estimated by the controller (RTDE `actual_TCP_force`, base frame), zeroable |
| `<name>/raw/get/wrench` | `sas::ForceSensorClient(node, "<name>/raw")` | the flange F/T sensor's raw reading (RTDE `ft_raw_wrench`), before the controller's payload compensation and zero; not zeroable |
| `<name>/get/tool_temperature`, `<name>/get/joint_temperatures` | `sas::URTemperatureClient(node, "<name>")`, C++ and Python (`from sas_robot_driver_ur import URTemperatureClient`) | the tool flange's temperature (where the e-Series F/T sensor sits) and the six joints', degrees Celsius, 10 Hz |

