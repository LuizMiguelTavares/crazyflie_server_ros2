# Crazyflie server (ROS 2)

A ROS 2 server for Crazyflie drones, built on [cflib](https://github.com/bitcraze/crazyflie-lib-python).
Each drone gets its own topics and services under `/cf<id>`, in one of two modes:

| Mode | Launch arguments | `cmd_vel` linear.z | Take-off / hold / land | Needs |
|---|---|---|---|---|
| Direct thrust | (default) | raw thrust, 0–60000 | yours | — |
| Onboard high-level (HLC) | `use_high_level:=true` | m/s in MANUAL (`manual_z_velocity:=true`), onboard althold | onboard HLC | Flow Deck |

In every mode, `cmd_vel` angular.x/y are roll/pitch in rad (or body rates in rad/s
with `use_body_rate:=true`) and angular.z is the yaw rate in rad/s.

Ported from the ROS 1 package `crazyflie_server` (branch `crazybop`). See
[Changes from the ROS 1 version](#changes-from-the-ros-1-version).

> **Not flight-tested in ROS 2 yet.** The logic is covered by offline tests, but
> validate each mode on the bench (propellers off) before flying.

## Setup (Ubuntu 24.04, ROS 2 Jazzy)

This repository is one package of a colcon workspace: clone it into `src/`.

```bash
mkdir -p ~/crazyflie_ws/src
git clone git@github.com:LuizMiguelTavares/crazyflie_server_ros2.git ~/crazyflie_ws/src/crazyflie_server
```

cflib is installed with pip in a virtual environment, at the workspace root, that also
sees the ROS packages:

```bash
cd ~/crazyflie_ws
python3 -m venv --system-site-packages venv && touch venv/COLCON_IGNORE
source venv/bin/activate && pip install cflib
```

Build (again only after adding files: `--symlink-install` picks up edits):

```bash
cd ~/crazyflie_ws
source venv/bin/activate && source /opt/ros/jazzy/setup.bash
python -m colcon build --symlink-install
```

In every new terminal:

```bash
cd ~/crazyflie_ws
source venv/bin/activate && source /opt/ros/jazzy/setup.bash && source install/setup.bash
```

Using `python -m colcon` inside the venv makes the nodes run with the venv's Python
(the one with cflib). The Crazyradio also needs the
[USB permissions](https://www.bitcraze.io/documentation/repository/crazyflie-lib-python/master/installation/usb_permissions/).

## Running

```bash
# Direct thrust: arm, then stream cmd_vel (linear.z = thrust)
ros2 launch crazyflie_server server.launch.py ids:=[7]
ros2 service call /cf7/arm std_srvs/srv/SetBool "{data: true}"

# HLC with Flow Deck, with manual attitude + vertical velocity and the Xbox controller
ros2 launch crazyflie_server server.launch.py ids:=[7] use_high_level:=true manual_z_velocity:=true
ros2 launch crazyflie_server xbox.launch.py id:=7
```

`ids:=[7,8]` starts several drones; launch arguments override `config/server.yaml`
only when given. Each id needs its radio URI, `cf<id>.uri`, in `config/server.yaml`
(cf1 to cf9 are already there); add a `cf<id>` entry there for a new drone.

### Interface (per drone, under `/cf<id>`)

| Name | Type | Mode |
|---|---|---|
| `cmd_vel` | `geometry_msgs/Twist` | all (HLC: only with `manual_z_velocity`) |
| `arm` | `std_srvs/SetBool` | direct thrust |
| `land` (thrust mode) | `std_srvs/Trigger` | direct thrust with `safety_land` |
| `takeoff`, `land` | `std_srvs/Trigger` | HLC |
| `manual`, `toggle_manual` | `std_srvs/Trigger` | HLC with `manual_z_velocity` |
| `kill`, `reset_kill` | `std_srvs/Trigger` | all |
| `/kill_all` | `std_srvs/Trigger` | all drones at once |
| `crazyflieIsFlying`, `crazyflieCanFly` | `std_msgs/Bool` | all |
| `crazyflieBatteryVoltage`, `crazyflieBatteryLevel` | `std_msgs/Float32` | all |
| `crazyflieZRange` and the optional `*_LOG` topics | `geometry_msgs/Vector3Stamped` | all |

`cmd_vel` is subscribed best-effort, so both reliable and best-effort publishers work.

### HLC states and safety

```
IDLE -> TAKEOFF -> HOLD <-> MANUAL -> LAND -> IDLE        kill: from any state
```

- **Takeoff** resets the Kalman filter, waits 2 s, arms, waits 1 s and takes off. It
  is refused without a Flow Deck or with the wrong estimator/controller.
- **HOLD <-> MANUAL**: `toggle_manual` (Xbox A). Going back to HOLD brakes smoothly
  to the handoff position.
- **cmd_vel failsafe** (MANUAL only): no command for `manual_cmd_timeout` → HOLD; a new
  command returns to MANUAL; no command for `failsafe_land_timeout` → LAND.
- **Priorities**: kill > land > failsafe > commands. Kill cuts the motors; call
  `reset_kill`, then take off again.

The Xbox node publishes `cmd_vel` only while the server has confirmed MANUAL;
A toggles, B lands, X kills (X > B > A when pressed together).

### Safety land in thrust mode

With `safety_land: true`, the thrust mode also offers `/cf<id>/land`: the server stops
forwarding `cmd_vel` and hands over to the onboard HLC, which brakes and hovers for
`hl_hold_duration` where the onboard EKF says the drone is, then lands (`hl_land_*`) and
disarms. Meant for a client that loses its own state (e.g. motion capture lost). It forces
PID + EKF, resets the EKF at every arm (on the ground) and needs the Flow Deck.

## Configuration

`config/server.yaml` documents every parameter. Any of them can
be set for one drone only with a `cf<id>` block:

```yaml
cf7:
  thrust_base_override: 28000  # HLC: write and persist posCtlPid.thrustBase
```

Unknown parameter names are reported at startup. Diagnostics for HLC flights are
described in [docs/diagnostics.md](docs/diagnostics.md).

## Code

```
crazyflie_server/
  flight.py       Config, DirectFlight (thrust) and HighLevelFlight (HLC state machine)  — no ROS
  diagnostics.py  session capture                                                       — no ROS
  server_node.py  ROS 2 node: cflib link, topics, services, telemetry
  xbox_node.py    ROS 2 node: joystick -> cmd_vel and services
```

The flight logic does not import ROS: the node passes it the cflib object, a logger
and calls `tick()` at 50 Hz, which runs the timed steps and the watchdog. Tests drive
it with a mocked Crazyflie and a fake clock. No radio is used by the tests:

```bash
cd ~/crazyflie_ws/src/crazyflie_server && python -m pytest test   # venv and ROS sourced
```

## Changes from the ROS 1 version

- ROS 2 Jazzy: Python launch files, executables `server` and `xbox`.
- The radio URIs moved from the code to `config/server.yaml` (`cf<id>.uri`), and
  `CFLIB_URI` is no longer read.
- Per-drone parameters use `cf<id>.<name>`; `thrust_base_override` is a number
  (0 = off) instead of `{enabled, value}`. The `command_topic` parameter is gone (use
  ROS 2 remapping).
- Xbox: `device_id` replaces `/dev/input/js0`; axes are `[index, sign]`; topic and
  service names are fixed (remap them if needed). Check the axis indices: the ROS 2
  joy driver may number them differently.
- HLC timed steps and the cmd_vel watchdog run in a 50 Hz tick (the ROS 1 watchdog
  ran at 10 Hz); a step may start up to 20 ms after its nominal time.
- Diagnostics schema 2: explicit `transition`, `service`, `link` and `failsafe`
  events replace the method enter/exit records.

## Known issues

Carried over from ROS 1 on purpose, so this port behaves like the code that flew:

1. **The Xbox node repeats its last command** if `/joy` stops (controller
   disconnected), so the server's cmd_vel watchdog does not trigger.
2. **Radio link loss is not handled**: there is no reconnection, and what the drone
   does depends only on the firmware.
3. **Direct thrust mode has no server-side watchdog**: if `cmd_vel` stops, only the
   firmware's setpoint timeout acts.
4. Only one Crazyradio has been used (every URI in `server.yaml` is `radio://0`);
   a second one (`radio://1/...`) is untested.
