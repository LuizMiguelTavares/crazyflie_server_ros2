# Flight diagnostics

Session capture for HLC flights (`use_high_level:=true`), on by default
(`diagnostics_enabled`). It only observes: it sends no control commands, writes no
parameters, and nothing it records feeds back into control.

Each server run creates one directory per drone under `diagnostics_directory`
(default `~/.ros/crazyflie_sessions/<time>_cf<id>_<uuid>`); the server prints it as
`Flight diagnostics: <directory>`. Start the server before the Xbox node, stop it
with Ctrl+C after landing or kill, and send the **whole directory** for analysis.

| File | Content |
|---|---|
| `metadata.json` | schema (2), host, PID, start clocks, drone id and its full configuration |
| `events.jsonl` | one event per line (below) |
| `summary.json` | writer drops, errors and drain status; written on shutdown, so a missing file means the shutdown was incomplete |

Files are flushed every second: a crash may lose the last second. The writer queue
never blocks the flight code; when it is full, records are dropped and counted in
`summary.json`.

## Events

Every record has `kind`, `seq`, `unix_ns`, `monotonic_ns` and `state`: the flight
state when the event was recorded (`state`, `killed`, `armed`, `ready`,
`generation`, `failsafe_since`), not a firmware acknowledgement.

| kind | Meaning |
|---|---|
| `transition` | flight state change (`previous`, `new`) |
| `service` | reply of a service (`name`, `success`, `message`) |
| `failsafe` | `action`: `hold` (cmd_vel timeout, with `handoff_success`), `land` or `recovered` |
| `link` | `connected`, `disconnected`, `connection failed`/`lost` (with `message`) |
| `crtp_sent` | packet handed to cflib (**not** proof the drone executed it): `port`, `channel`, `hex`; setpoints also decoded in `rpyt_wire` |
| `parameters` | snapshot of all firmware parameters when the link was ready |
| `parameter_update` | firmware reply for `posCtlPid.thrustBase` |
| `telemetry` | one log block: `block`, `cf_timestamp_ms`, `values` |
| `log_requested`, `log_started`, `log_error`, `missing_variable` | telemetry setup |
| `joystick` | event from the Xbox node in `source`: `configuration`, `button_edges`, `request`, `reply` |

`rpyt_wire.althold_vz` is meaningful only with althold active (MANUAL); a zero field
during KILL is not a flight request.

## Telemetry blocks

Vertical blocks run at `diagnostics_period_ms` (20 ms, 50 Hz); horizontal blocks at
50 ms (20 Hz, enough for the ~0.8 Hz HOLD oscillation seen on CF7); context, motors
and covariances at 100 ms. Default total: 210 log packets/s, at most six floats each.
The optional telemetry topics of the server add to this load.

| Block | Variables |
|---|---|
| `vertical` | estimated z/vz, velocity target, VZ P/I, actuator thrust |
| `reference` | planner z/vz/az, `mode_z` (0 disabled, 1 position, 2 velocity), position I, velocity D |
| `context` | roll/pitch, acc z, battery, range, supervisor bits |
| `motors` | four motors, controller thrust, velocity feed-forward |
| `xy_state` | x/y/vx/vy, `mode_x`/`mode_y` |
| `xy_control` | position targets, body-frame velocity targets, desired roll/pitch |
| `flow` | raw deltaX/deltaY, squal, shutter, motion flags, outlier count (uint8, wraps) |
| `xy_imu` | yaw, gyro x/y, acc x/y, flow measurement std |
| `xy_uncertainty` | varPX/varPY, varX/varY, VXi/VYi |

Units follow the firmware: m, m/s, m/s², acc in g, angles in degrees, gyro in deg/s,
range in mm, battery in V, thrust and motors in raw units.

## Interpretation

- `cf_timestamp_ms` is the Crazyflie's 24-bit millisecond clock (wraps every ~4.66 h):
  unwrap it per block. Host reception time includes radio and queue latency.
- Blocks are not atomic with each other or with the controller. Timestamp gaps
  reveal radio/log gaps; an event shorter than the log period may go unseen.
- Flow deltas are instantaneous samples, not accumulated motion: do not divide them
  by the log period to get a velocity.
- Xbox events carry their own clocks inside `source`. Compare monotonic clocks only
  when both nodes run on the same computer.
- Covariance alone does not prove the estimate is right: telling real drift from
  estimate drift needs an external position reference.
