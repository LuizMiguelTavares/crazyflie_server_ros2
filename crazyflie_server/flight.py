"""Flight logic for one Crazyflie, independent of ROS.

The server node owns the cflib link and calls these classes. Tests drive them with
a mock `cf`, a fake clock and a mock logger. Angles arrive in rad, rates in rad/s.
"""
import math
import threading
import time
from dataclasses import dataclass

IDLE, TAKEOFF, HOLD, MANUAL, LAND = 'IDLE', 'TAKEOFF', 'HOLD', 'MANUAL', 'LAND'

# With althold on, the thrust field of a setpoint is a vertical velocity:
# vz = (raw - 32767) / 32767 m/s (firmware crtp_commander_rpyt.c).
ZERO_VZ = 32767

# Parameters of real deck drivers that a simulated firmware (CrazySim SITL) lacks:
# skipped with a warning when absent from the parameter TOC, set normally otherwise.
OPTIONAL_PARAMS = {'motion.adaptive', 'motion.disable'}  # PMW3901 Flow Deck driver


@dataclass
class Config:
    """Every server parameter; the defaults match config/server.yaml."""

    uri: str = ''  # cflib link, set per drone as cf<id>.uri
    # Onboard controller: 1 PID, 2 Mellinger, 3 INDI, 4 Brescianini.
    stabilizer_controller: int = 1
    # Onboard estimator: 1 complementary, 2 EKF, 3 unscented Kalman filter.
    stabilizer_estimator: int = 3
    use_body_rate: bool = False  # cmd_vel angular.x/y are rates instead of angles
    use_high_level: bool = False  # take-off/hold/land by the onboard HLC (Flow Deck)
    manual_z_velocity: bool = False  # HLC only: MANUAL mode with onboard vz control
    thrust_base_override: int = 0  # HLC only: >0 writes and persists posCtlPid.thrustBase
    # Thrust mode only: a land service that hands over to the onboard HLC (hover, then land
    # where the onboard estimate says it is). Forces PID + EKF; needs the Flow Deck.
    safety_land: bool = False

    # Optional telemetry topics.
    pos_LOG: bool = False
    vel_LOG: bool = False
    ang_LOG: bool = False
    thrust_LOG: bool = False
    acc_LOG: bool = False
    gyro_raw_LOG: bool = False
    gyro_LOG: bool = False
    # Motors: /cf{id}/motors (sensor_msgs/JointState, every 10 ms): position = motor.m1..m4, the
    # value each motor gets (after the onboard clipping); effort = motor.m1req..m4req, the value the
    # power distribution asked for (before clipping: outside the motor range means it saturated).
    # /cf{id}/motorRpm (every 20 ms): velocity = motor.m1_rpm..m4_rpm, the measured speed.
    motors_LOG: bool = False

    # High-level commander.
    hl_takeoff_height: float = 0.5
    hl_takeoff_duration: float = 3.0
    hl_land_height: float = 0.0
    hl_land_duration: float = 3.0
    hl_hold_duration: float = 2.0
    manual_cmd_timeout: float = 0.5
    failsafe_land_timeout: float = 10.0

    # Clock sync and IMU at the real sample time (crazyflie_estimation; needs the timesync
    # app on the drone): publishes imu, cmd_sent and clock_sync.
    time_sync: bool = False
    time_sync_imu_filtered: bool = False  # IMU after the onboard low-pass filters

    # Session capture (HLC only).
    diagnostics_enabled: bool = True
    diagnostics_directory: str = '~/.ros/crazyflie_sessions'
    diagnostics_period_ms: int = 20

    def __post_init__(self):
        if self.manual_z_velocity and not self.use_high_level:
            raise ValueError('manual_z_velocity requires use_high_level')
        if self.safety_land and self.use_high_level:
            raise ValueError('safety_land is for thrust mode; the HLC mode already has land')
        value = self.thrust_base_override
        if isinstance(value, bool) or not isinstance(value, int) or not 0 <= value <= 0xFFFF:
            raise ValueError('thrust_base_override must be 0 (disabled) or a uint16')
        if self.use_high_level:
            times = (self.hl_takeoff_duration, self.hl_land_duration, self.hl_hold_duration,
                     self.manual_cmd_timeout, self.failsafe_land_timeout)
            if (not all(math.isfinite(t) and t > 0 for t in times)
                    or not math.isfinite(self.hl_takeoff_height)
                    or not 0 <= self.hl_land_height < self.hl_takeoff_height):
                raise ValueError('Invalid HLC heights, durations or timeouts')


def clamp(value, low, high):
    return max(low, min(high, value))


def _quietly(send, *args):
    try:
        send(*args)
    except Exception:
        pass


class Flight:
    """Arming, kill and emergency stop: the part shared by both flight modes."""

    def __init__(self, cf, config, log, clock=time.monotonic):
        self.cf = cf
        self.config = config
        self.log = log
        self.clock = clock
        self.lock = threading.RLock()
        self.armed = False
        self.killed = False
        self.on_event = lambda kind, **data: None  # replaced by diagnostics

    def tick(self):
        """Called by the node at 50 Hz."""

    def set_armed(self, armed, reason):
        if armed and self.killed:
            return False, 'cannot arm while kill is active'
        try:
            if not armed:
                self.cf.commander.send_setpoint(0, 0, 0, 0)
                _quietly(self.cf.commander.send_stop_setpoint)
            self.cf.platform.send_arming_request(bool(armed))
        except Exception as exc:
            return False, f'arm request failed: {exc}'
        self.armed = bool(armed)
        state = 'armed' if self.armed else 'disarmed'
        self.log.warning(f'{state} by {reason}')
        return True, state

    def kill(self, reason='kill'):
        with self.lock:
            self.killed = True
            self.armed = False
            self.log.error(f'KILL triggered by {reason}')
            self.emergency_stop(repeats=5)

    def emergency_stop(self, repeats=3):
        """Zero thrust, stop setpoint and disarm; repeated in case packets are lost."""
        for i in range(repeats):
            _quietly(self.cf.commander.send_setpoint, 0, 0, 0, 0)
            _quietly(self.cf.commander.send_stop_setpoint)
            _quietly(self.cf.platform.send_arming_request, False)
            self.armed = False
            if i < repeats - 1:
                time.sleep(0.02)

    def close(self):
        self.emergency_stop(repeats=2)
        _quietly(self.cf.close_link)


class DirectFlight(Flight):
    """Streams cmd_vel to the firmware: roll and pitch (angles or rates), yaw rate and
    raw thrust in linear.z. Commands are ignored until the drone is armed.

    With safety_land, `land` hands over to the onboard HLC: a relative go_to of zero brakes
    and hovers where the onboard EKF (Flow Deck) thinks the drone is, then it lands and
    disarms; cmd_vel is ignored from the handover on. The EKF is reset at every arm, on
    the ground, so its frame starts there."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.landing = False
        self.generation = 0  # invalidates scheduled steps
        self._pending = None  # (due time, action)

    def configure(self):
        stab_mode = 0 if self.config.use_body_rate else 1  # 0 rate, 1 angle
        controller, estimator = self.config.stabilizer_controller, self.config.stabilizer_estimator
        if self.config.safety_land and (controller, estimator) != (1, 2):
            self.log.warning('safety_land: using PID (1) and EKF (2), as the HLC landing needs')
            controller, estimator = 1, 2
        params = {
            'flightmode.althold': 0,  # undo a previous HLC manual session
            'stabilizer.controller': controller,
            'stabilizer.estimator': estimator,
            'flightmode.stabModeRoll': stab_mode,
            'flightmode.stabModePitch': stab_mode,
            'flightmode.stabModeYaw': 0,
        }
        try:
            for name, value in params.items():
                self.cf.param.set_value(name, value)
        except Exception as exc:
            self.log.warning(f'param set failed: {exc}')
        self.log.info('waiting for arm before accepting commands')

    def set_armed(self, armed, reason):
        with self.lock:
            if armed and self.landing:
                return False, 'cannot arm while landing'
            if armed and self.config.safety_land:
                try:  # restart the onboard estimate here, on the ground (the firmware clears it)
                    self.cf.param.set_value('kalman.resetEstimation', '1')
                except Exception as exc:
                    return False, f'EKF reset failed: {exc}'
            return super().set_armed(armed, reason)

    def command(self, roll, pitch, yaw_rate, thrust):
        if self.landing:
            return  # the HLC has authority until the landing ends
        if self.killed:
            self.log.warning('ignoring command: kill is active', throttle_duration_sec=1.0)
            self.emergency_stop(repeats=1)
        elif not self.armed:
            self.cf.commander.send_setpoint(0, 0, 0, 0)
        elif not math.isfinite(thrust):
            self.log.warning('received invalid thrust')
            self.cf.commander.send_setpoint(0, 0, 0, 0)
        else:
            self.cf.commander.send_setpoint(
                math.degrees(roll), math.degrees(pitch), -math.degrees(yaw_rate),
                int(clamp(thrust, 0, 60000)))

    def reset_kill(self):
        self._cancel()
        self.landing = False
        self.killed = False
        self.armed = False
        try:
            self.cf.commander.send_setpoint(0, 0, 0, 0)
        except Exception as exc:
            return False, f'reset_kill failed: {exc}'
        self.log.warning('kill reset; arm before sending commands')
        return True, 'kill reset'

    # ---- safety land through the onboard HLC (safety_land) ----------------------

    def _schedule(self, delay, action):
        self._cancel()
        self._pending = (self.clock() + delay, action)

    def _cancel(self):
        self.generation += 1
        self._pending = None

    def tick(self):
        with self.lock:
            if self.killed or not self._pending or self.clock() < self._pending[0]:
                return
            action = self._pending[1]
            self._pending = None
            try:
                action()
            except Exception as exc:
                self.log.error(f'safety land failed: {exc}')

    def land(self):
        """Hover where the onboard estimate says the drone is, then land and disarm."""
        with self.lock:
            if not self.config.safety_land:
                return False, 'land in thrust mode requires safety_land'
            if self.killed or not self.armed:
                return False, 'land requires an armed drone and no kill'
            if self.landing:
                return True, 'already landing'
            self.landing = True  # blocks cmd_vel before releasing authority
            try:
                # Same handover as the HLC HOLD: the HLC starts from the estimated position,
                # velocity and yaw, and a relative go_to of zero brakes to a stop there
                self.cf.commander.send_notify_setpoint_stop()
                self.cf.high_level_commander.go_to(
                    0, 0, 0, 0, self.config.hl_hold_duration, relative=True, linear=False)
                self._schedule(self.config.hl_hold_duration, self._start_land)
            except Exception as exc:
                return False, f'safety land handover failed: {exc}'
            self.log.warning(f'SAFETY LAND: onboard HLC hovers {self.config.hl_hold_duration:.1f} s, '
                             'then lands')
            return True, 'HLC hover, then land'

    def _start_land(self):
        self.cf.high_level_commander.land(
            self.config.hl_land_height, self.config.hl_land_duration, yaw=None)
        self._schedule(self.config.hl_land_duration + 1.0, self._finish_land)
        self.log.warning('SAFETY LAND: landing')

    def _finish_land(self):
        self.cf.high_level_commander.stop()
        self.cf.platform.send_arming_request(False)
        self.armed = False
        self.landing = False
        self.log.warning('SAFETY LAND: landed, disarm sent')

    def kill(self, reason='kill'):
        with self.lock:
            self._cancel()
            if self.landing:
                _quietly(self.cf.high_level_commander.stop)
            self.landing = False
            super().kill(reason)


class HighLevelFlight(Flight):
    """Take-off, position hold and landing by the onboard high-level commander (HLC),
    using the Flow Deck and the onboard EKF; no motion capture.

    With manual_z_velocity, HOLD can hand over to MANUAL: cmd_vel then gives roll and
    pitch (angles or rates), yaw rate and vertical velocity to the onboard althold. If
    cmd_vel stops, the drone returns to HOLD; after failsafe_land_timeout it lands.

        IDLE -> TAKEOFF -> HOLD <-> MANUAL -> LAND -> IDLE     (kill: from anywhere)
    """

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self._state = IDLE
        self.ready = False  # parameters set (and thrustBase persisted, when asked)
        self.generation = 0  # invalidates scheduled steps and late cflib replies
        self._pending = None  # (due time, action): next step of a timed sequence
        self.failsafe_since = None  # set while in HOLD because cmd_vel was lost
        self.last_command_at = None

    @property
    def state(self):
        return self._state

    @state.setter
    def state(self, new):
        if new != self._state:
            self.on_event('transition', previous=self._state, new=new)
        self._state = new

    @property
    def _manual_params(self):
        stab_mode = 0 if self.config.use_body_rate else 1
        return {'althold': 1, 'poshold': 0, 'posSet': 0,
                'stabModeRoll': stab_mode, 'stabModePitch': stab_mode, 'stabModeYaw': 0}

    # ---- setup -------------------------------------------------------------

    def _missing_optional(self, name):
        """True only for an OPTIONAL_PARAMS entry the connected firmware does not have."""
        return name in OPTIONAL_PARAMS and self.cf.param.toc.get_element_by_complete_name(name) is None

    def configure(self):
        """Called once every firmware parameter is known (cflib fully_connected)."""
        params = {'stabilizer.controller': 1, 'stabilizer.estimator': 2,  # PID + EKF
                  'motion.adaptive': 1,  # adaptive Flow Deck noise: steadier HOLD on CF7
                  'velCtlPid.vxKp': 20, 'velCtlPid.vyKp': 20}  # tuned for HOLD on CF7
        if self.config.manual_z_velocity:
            params.update({'flightmode.' + k: v for k, v in self._manual_params.items()})
        with self.lock:
            try:
                for name, value in params.items():
                    if self._missing_optional(name):
                        self.log.warning(f'{name} not in firmware, skipped (simulation?)')
                        continue
                    self.cf.param.set_value(name, value)
                self.cf.high_level_commander.stop()
                self.cf.commander.send_notify_setpoint_stop()
                if self.config.thrust_base_override:
                    self._persist_thrust_base()
                else:
                    self.ready = True
                    self.log.info('HLC IDLE; call takeoff and land')
            except Exception as exc:
                self.log.error(f'HLC initialization failed: {exc}')

    def _persist_thrust_base(self):
        """Write thrustBase, store it once the firmware echoes it, then read the stored
        value back. Takeoff stays unavailable until all three succeed."""
        name, target, generation = 'posCtlPid.thrustBase', self.config.thrust_base_override, self.generation
        awaiting_echo = [True]

        def stored_state(_, state):
            with self.lock:
                if generation != self.generation:
                    return
                if state is None or not state.is_stored or int(state.stored_value) != target:
                    self.log.error(f'{name} persistent readback failed')
                    return
                self.ready = True
                self.log.info(f'{name}={target} persisted; HLC IDLE')

        def stored(_, success):
            with self.lock:
                if generation != self.generation:
                    return
                if not success:
                    self.log.error(f'{name} persistent store failed')
                    return
                try:
                    self.cf.param.persistent_get_state(name, stored_state)
                except Exception as exc:
                    self.log.error(f'{name} persistent readback failed: {exc}')

        def echoed(_, value):
            if not awaiting_echo[0]:
                return
            awaiting_echo[0] = False
            self.cf.param.remove_update_callback('posCtlPid', 'thrustBase', echoed)
            with self.lock:
                if generation != self.generation:
                    return
                if int(value) != target:
                    self.log.error(f'{name} readback {value}, expected {target}')
                    return
                try:
                    self.cf.param.persistent_store(name, stored)
                except Exception as exc:
                    self.log.error(f'{name} persistent store failed: {exc}')

        self.cf.param.add_update_callback(group='posCtlPid', name='thrustBase', cb=echoed)
        try:
            self.cf.param.set_value(name, target)
        except Exception:
            self.cf.param.remove_update_callback('posCtlPid', 'thrustBase', echoed)
            raise
        self.log.info(f'persisting {name}={target}; takeoff waits for confirmation')

    # ---- timed steps and watchdog ---------------------------------------------

    def _schedule(self, delay, action):
        self._cancel()
        self._pending = (self.clock() + delay, action)

    def _cancel(self):
        self.generation += 1
        self._pending = None

    def tick(self):
        """Run the due step of a timed sequence, then the cmd_vel watchdog."""
        with self.lock:
            if not self.ready or self.killed:
                return
            if self._pending and self.clock() >= self._pending[0]:
                action = self._pending[1]
                self._pending = None
                try:
                    action()
                except Exception as exc:
                    self.log.error(f'HLC {self.state} failed: {exc}')
            self._watchdog(self.clock())

    def _watchdog(self, now):
        if self.state == MANUAL and now - self.last_command_at >= self.config.manual_cmd_timeout:
            ok, message = self._hold()
            self.failsafe_since = self.clock()
            if ok:
                self.log.warning('FAILSAFE HOLD: cmd_vel timeout')
            else:
                self.log.error(f'FAILSAFE HOLD handoff failed: {message}')
            self.on_event('failsafe', action='hold', reason='cmd_vel_timeout', handoff_success=ok)
        elif (self.state == HOLD and self.failsafe_since is not None
              and now - self.failsafe_since >= self.config.failsafe_land_timeout):
            self.log.error('SAFETY LAND: prolonged cmd_vel loss')
            self.on_event('failsafe', action='land', reason='cmd_vel_timeout')
            self.land()

    # ---- takeoff: reset Kalman, wait, arm, wait, take off, HOLD ---------------

    def takeoff(self):
        with self.lock:
            if not self.ready or self.killed or self.state != IDLE:
                return False, 'HLC must be ready, IDLE and not killed'
            try:
                values = self.cf.param.values
                deck = values.get('deck', {})
                if not any(int(deck.get(name, 0)) for name in ('bcFlow', 'bcFlow2')):
                    return False, 'Flow Deck not detected'
                flow_disabled = (not self._missing_optional('motion.disable')
                                 and int(values['motion']['disable']) != 0)
                if (int(values['stabilizer']['estimator']) != 2
                        or int(values['stabilizer']['controller']) != 1
                        or flow_disabled):
                    return False, 'HLC requires EKF, PID and enabled optical flow'
                self.cf.param.set_value('kalman.resetEstimation', '1')
                self.state = TAKEOFF
                self._schedule(0.1, self._finish_estimator_reset)
            except Exception as exc:
                return False, f'HLC takeoff failed: {exc}'
            self.log.info('HLC resetting Kalman before takeoff')
            return True, f'HLC takeoff to {self.config.hl_takeoff_height:.2f} m scheduled'

    def _finish_estimator_reset(self):
        self.cf.param.set_value('kalman.resetEstimation', '0')
        self._schedule(2.0, self._arm_for_takeoff)  # fixed settling time, not a convergence test
        self.log.info('HLC waiting 2 s after Kalman reset')

    def _arm_for_takeoff(self):
        ok, message = self.set_armed(True, 'HLC takeoff')
        if not ok:
            self.state = IDLE
            self.log.error(f'HLC takeoff cancelled: {message}')
            return
        self._schedule(1.0, self._start_takeoff)

    def _start_takeoff(self):
        self.cf.commander.send_notify_setpoint_stop()
        self.cf.high_level_commander.takeoff(
            self.config.hl_takeoff_height, self.config.hl_takeoff_duration, yaw=None)
        self._schedule(self.config.hl_takeoff_duration, self._takeoff_done)
        self.log.info('HLC TAKEOFF')

    def _takeoff_done(self):
        # The HLC keeps the takeoff endpoint by itself: only the label changes.
        self.state = HOLD
        self.log.info('HLC HOLD (planned takeoff duration elapsed)')

    # ---- HOLD <-> MANUAL --------------------------------------------------------

    def manual(self):
        """HOLD -> MANUAL, once the firmware has confirmed the althold parameters."""
        with self.lock:
            if (not self.config.manual_z_velocity or not self.ready or self.killed
                    or self.state not in (HOLD, MANUAL)):
                return False, 'MANUAL requires HLC HOLD and manual_z_velocity'
            confirmed = self.cf.param.values.get('flightmode', {})
            if any(int(confirmed.get(k, -1)) != v for k, v in self._manual_params.items()):
                return False, 'Manual flightmode parameters not confirmed'
            if self.state == MANUAL:
                return True, 'MANUAL already active'
            self._cancel()
            self.state = MANUAL
            self.failsafe_since = None
            self.last_command_at = self.clock()
            # The first streamed setpoint takes priority over the HLC; ZERO_VZ holds altitude.
            self.cf.commander.send_setpoint(0, 0, 0, ZERO_VZ)
            return True, 'MANUAL: attitude and onboard vertical velocity'

    def toggle_manual(self):
        """HOLD <-> MANUAL. A successful reply is exactly 'MANUAL' or 'HOLD'."""
        with self.lock:
            if (not self.config.manual_z_velocity or not self.ready or self.killed
                    or self.state not in (HOLD, MANUAL)):
                return False, 'Toggle requires HOLD or MANUAL'
            if self.state == HOLD:
                ok, message = self.manual()
                return ok, 'MANUAL' if ok else message
            return self._hold()

    def _hold(self):
        """MANUAL -> HOLD at the current position."""
        self.state = HOLD  # blocks manual commands before releasing authority
        self.failsafe_since = None
        self._cancel()
        try:
            # notify_setpoint_stop hands the estimated position, velocity and yaw to the
            # HLC; a smooth relative go_to of zero then brakes to a stop here (it may
            # overshoot and come back). The HLC keeps that endpoint by itself.
            self.cf.commander.send_notify_setpoint_stop()
            self.cf.high_level_commander.go_to(
                0, 0, 0, 0, self.config.hl_hold_duration, relative=True, linear=False)
        except Exception as exc:
            return False, f'HLC hold handoff failed: {exc}'
        self.log.info(f'HLC HOLD (settling over {self.config.hl_hold_duration:.2f} s)')
        return True, 'HOLD'

    def manual_command(self, roll, pitch, yaw_rate, vz):
        """cmd_vel while in MANUAL; a command also recovers MANUAL from a failsafe HOLD."""
        with self.lock:
            in_failsafe = self.state == HOLD and self.failsafe_since is not None
            if not self.ready or self.killed or not (self.state == MANUAL or in_failsafe):
                return
            if not all(math.isfinite(v) for v in (roll, pitch, yaw_rate, vz)):
                self.log.warning('ignoring non-finite manual command', throttle_duration_sec=1.0)
                return
            if in_failsafe:
                # A command at or after the LAND deadline cannot recover MANUAL.
                if self.clock() - self.failsafe_since >= self.config.failsafe_land_timeout:
                    self._watchdog(self.clock())
                    return
                ok, message = self.manual()
                if not ok:
                    self.log.warning(f'failsafe recovery failed: {message}', throttle_duration_sec=1.0)
                    return
                self.log.warning('cmd_vel restored; MANUAL control recovered')
                self.on_event('failsafe', action='recovered')
            self.last_command_at = self.clock()
            raw_vz = int(round(ZERO_VZ * (1.0 + clamp(vz, -1.0, 1.0))))
            self.cf.commander.send_setpoint(
                math.degrees(roll), math.degrees(pitch), -math.degrees(yaw_rate), raw_vz)

    # ---- landing, kill and link -------------------------------------------------

    def land(self):
        with self.lock:
            if not self.ready or self.killed or self.state not in (HOLD, MANUAL):
                return False, 'HLC land requires HOLD or MANUAL'
            # Block manual commands before releasing authority; a failed land stays blocked.
            self.state = LAND
            self.failsafe_since = None
            self._cancel()
            try:
                self.cf.commander.send_notify_setpoint_stop()
                self.cf.high_level_commander.land(
                    self.config.hl_land_height, self.config.hl_land_duration, yaw=None)
                # Let the onboard trajectory finish before disarming.
                self._schedule(self.config.hl_land_duration + 1.0, self._finish_land)
            except Exception as exc:
                return False, f'HLC land failed: {exc}'
            self.log.info('HLC LAND')
            return True, 'HLC landing'

    def _finish_land(self):
        self.cf.high_level_commander.stop()
        self.cf.platform.send_arming_request(False)
        self.armed = False
        self.state = IDLE
        self.log.info('HLC IDLE, disarm sent')

    def kill(self, reason='kill'):
        with self.lock:
            self._cancel()
            self.failsafe_since = None
            super().kill(reason)

    def reset_kill(self):
        with self.lock:
            try:
                self._cancel()
                self._finish_land()
                self.cf.commander.send_notify_setpoint_stop()
                self.killed = False
            except Exception as exc:
                return False, f'HLC reset_kill failed: {exc}'
            return True, 'kill reset; HLC IDLE, call takeoff'

    def on_disconnected(self):
        with self.lock:
            self.ready = False
            self._cancel()

    def close(self):
        self.on_disconnected()
        super().close()
