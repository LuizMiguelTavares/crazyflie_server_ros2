"""Flight state machine, priorities and failsafe, without ROS or a radio."""
import math
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

from crazyflie_server.flight import (HOLD, IDLE, LAND, MANUAL, TAKEOFF, Config,
                                     DirectFlight, HighLevelFlight)


class Clock:
    now = 0.0

    def __call__(self):
        return self.now


@pytest.fixture
def clock():
    return Clock()


@pytest.fixture
def f(clock):
    """HLC flight hovering in HOLD, with the manual flight-mode parameters confirmed."""
    config = Config(use_high_level=True, manual_z_velocity=True, failsafe_land_timeout=5.0)
    flight = HighLevelFlight(Mock(), config, Mock(), clock)
    flight.cf.param.values = {'flightmode': flight._manual_params}
    flight.emergency_stop = Mock()
    flight.on_event = Mock()
    flight.ready = True
    flight.armed = True
    flight.state = HOLD
    return flight


def at(clock, f, now):
    """Advance the clock and run the node's periodic tick."""
    clock.now = now
    f.tick()


def sent(f):
    return f.cf.commander.send_setpoint


# ---- configuration and thrustBase ---------------------------------------------

def test_config_validation():
    with pytest.raises(ValueError):
        Config(manual_z_velocity=True)
    with pytest.raises(ValueError):
        Config(thrust_base_override=70000)
    with pytest.raises(ValueError):
        Config(use_high_level=True, hl_land_height=1.0)


def test_disabled_thrust_base_override_never_writes_or_stores(f):
    f.ready = False
    f.configure()
    assert f.ready
    written = [c.args[0] for c in f.cf.param.set_value.call_args_list]
    assert 'posCtlPid.thrustBase' not in written
    f.cf.param.persistent_store.assert_not_called()


def test_optional_deck_parameter_is_skipped_only_when_firmware_lacks_it(f):
    def written():
        return [c.args[0] for c in f.cf.param.set_value.call_args_list]

    f.ready = False
    f.configure()  # real Crazyflie: the Mock TOC finds every parameter
    assert f.ready and 'motion.adaptive' in written()

    f.ready = False
    f.cf.param.set_value.reset_mock()
    f.cf.param.toc.get_element_by_complete_name.return_value = None  # SITL: no Flow Deck driver
    f.configure()
    assert f.ready and 'motion.adaptive' not in written()
    assert 'stabilizer.estimator' in written()


def test_thrust_base_is_stored_only_after_matching_value_and_verified(clock):
    f = HighLevelFlight(Mock(), Config(use_high_level=True, thrust_base_override=28000), Mock(), clock)
    f.configure()
    assert not f.ready
    assert not f.takeoff()[0]
    f.cf.param.set_value.assert_any_call('posCtlPid.thrustBase', 28000)
    f.cf.param.persistent_store.assert_not_called()

    echoed = f.cf.param.add_update_callback.call_args.kwargs['cb']
    echoed('posCtlPid.thrustBase', '28000')
    stored = f.cf.param.persistent_store.call_args.args[1]
    assert not f.ready
    stored('posCtlPid.thrustBase', True)
    readback = f.cf.param.persistent_get_state.call_args.args[1]
    readback('posCtlPid.thrustBase', NS(is_stored=True, stored_value=28000))
    assert f.ready
    f.cf.param.persistent_store.assert_called_once()
    f.cf.param.persistent_get_state.assert_called_once()


def test_thrust_base_mismatch_or_store_failure_keeps_takeoff_blocked(clock):
    f = HighLevelFlight(Mock(), Config(use_high_level=True, thrust_base_override=28000), Mock(), clock)
    f._persist_thrust_base()
    f.cf.param.add_update_callback.call_args.kwargs['cb']('posCtlPid.thrustBase', '36000')
    f.cf.param.persistent_store.assert_not_called()
    assert not f.ready

    f.cf.reset_mock()
    f._persist_thrust_base()
    f.cf.param.add_update_callback.call_args.kwargs['cb']('posCtlPid.thrustBase', '28000')
    f.cf.param.persistent_store.call_args.args[1]('posCtlPid.thrustBase', False)
    f.cf.param.persistent_get_state.assert_not_called()
    assert not f.ready


def test_thrust_base_readback_mismatch_and_disconnect_guard(clock):
    f = HighLevelFlight(Mock(), Config(use_high_level=True, thrust_base_override=28000), Mock(), clock)
    f._persist_thrust_base()
    f.cf.param.add_update_callback.call_args.kwargs['cb']('posCtlPid.thrustBase', '28000')
    f.cf.param.persistent_store.call_args.args[1]('posCtlPid.thrustBase', True)
    readback = f.cf.param.persistent_get_state.call_args.args[1]
    readback('posCtlPid.thrustBase', NS(is_stored=True, stored_value=36000))
    assert not f.ready
    f.on_disconnected()  # a late reply from the old link is ignored
    readback('posCtlPid.thrustBase', NS(is_stored=True, stored_value=28000))
    assert not f.ready


# ---- takeoff sequence (timed steps run by tick) ----------------------------------

def test_takeoff_sequence(f, clock):
    f.state = IDLE
    f.armed = False
    f.cf.param.values.update(deck={'bcFlow2': 1}, motion={'disable': 0},
                             stabilizer={'estimator': 2, 'controller': 1})
    assert f.takeoff()[0]
    assert f.state == TAKEOFF
    f.cf.param.set_value.assert_called_with('kalman.resetEstimation', '1')
    at(clock, f, 0.09)
    f.cf.param.set_value.assert_called_with('kalman.resetEstimation', '1')
    at(clock, f, 0.11)
    f.cf.param.set_value.assert_called_with('kalman.resetEstimation', '0')
    at(clock, f, 2.10)
    f.cf.platform.send_arming_request.assert_not_called()
    at(clock, f, 2.12)
    f.cf.platform.send_arming_request.assert_called_once_with(True)
    at(clock, f, 3.13)
    f.cf.high_level_commander.takeoff.assert_called_once_with(0.5, 3.0, yaw=None)
    assert f.state == TAKEOFF
    at(clock, f, 6.14)
    assert f.state == HOLD


def test_takeoff_requires_flow_deck_and_idle(f):
    assert not f.takeoff()[0]  # HOLD
    f.state = IDLE
    f.cf.param.values.update(deck={}, motion={'disable': 0},
                             stabilizer={'estimator': 2, 'controller': 1})
    assert f.takeoff() == (False, 'Flow Deck not detected')


def test_takeoff_checks_motion_disable_only_when_firmware_has_it(f):
    f.state = IDLE
    f.cf.param.values.update(deck={'bcFlow2': 1}, motion={'disable': 1},
                             stabilizer={'estimator': 2, 'controller': 1})
    assert f.takeoff() == (False, 'HLC requires EKF, PID and enabled optical flow')

    del f.cf.param.values['motion']  # SITL: no Flow Deck driver parameters
    f.cf.param.toc.get_element_by_complete_name.return_value = None
    assert f.takeoff()[0] and f.state == TAKEOFF


def test_old_takeoff_step_cannot_overwrite_land(f, clock):
    f._schedule(1, f._takeoff_done)
    f.land()
    at(clock, f, 1.0)
    assert f.state == LAND


# ---- MANUAL and the cmd_vel failsafe ---------------------------------------------

def test_watchdog_accepts_zero_and_ignores_invalid_command(f, clock):
    assert f.manual()[0]
    clock.now = 0.4
    f.manual_command(0, 0, 0, 0)
    at(clock, f, 0.8)
    assert f.state == MANUAL
    f.manual_command(0, 0, 0, math.nan)
    at(clock, f, 0.91)
    assert f.state == HOLD
    assert f.failsafe_since is not None
    f.cf.high_level_commander.go_to.assert_called_once()
    f.on_event.assert_any_call('failsafe', action='hold', reason='cmd_vel_timeout', handoff_success=True)


def test_failsafe_recovers_using_existing_manual_handoff(f, clock):
    f.manual()
    at(clock, f, 0.5)
    assert f.failsafe_since is not None
    sent(f).reset_mock()
    clock.now = 1.0
    f.manual_command(0, 0, 0, 0.3)
    assert f.state == MANUAL
    assert f.failsafe_since is None
    assert sent(f).call_count == 2
    sent(f).assert_any_call(0, 0, 0, 32767)
    f.on_event.assert_any_call('failsafe', action='recovered')
    at(clock, f, 5.6)
    assert f.state == HOLD  # a new cmd_vel timeout, not the old LAND


def test_failsafe_lands_and_blocks_late_commands(f, clock):
    f.manual()
    at(clock, f, 0.5)
    sent(f).reset_mock()
    at(clock, f, 5.5)
    assert f.state == LAND
    assert f.failsafe_since is None
    f.cf.high_level_commander.land.assert_called_once()
    f.manual_command(0, 0, 0, 1)
    sent(f).assert_not_called()
    f.on_event.assert_any_call('failsafe', action='land', reason='cmd_vel_timeout')


def test_cmd_at_land_deadline_cannot_recover_manual(f, clock):
    f.manual()
    at(clock, f, 0.5)
    sent(f).reset_mock()
    clock.now = 5.5
    f.manual_command(0, 0, 0, 1)
    assert f.state == LAND
    sent(f).assert_not_called()
    f.cf.high_level_commander.land.assert_called_once()


def test_failed_hold_handoff_still_starts_land_countdown(f, clock):
    f.manual()
    f.cf.high_level_commander.go_to.side_effect = RuntimeError('link error')
    at(clock, f, 0.5)
    assert f.state == HOLD
    assert f.failsafe_since is not None
    f.on_event.assert_any_call('failsafe', action='hold', reason='cmd_vel_timeout', handoff_success=False)
    at(clock, f, 5.5)
    f.cf.high_level_commander.land.assert_called_once()


def test_toggled_hold_does_not_recover_or_land_automatically(f, clock):
    f.manual()
    assert f.toggle_manual()[0]
    clock.now = 10.0
    f.manual_command(0, 0, 0, 1)
    f.tick()
    assert f.state == HOLD
    assert f.failsafe_since is None
    f.cf.high_level_commander.land.assert_not_called()


def test_explicit_land_and_kill_preempt_failsafe(f, clock):
    f.manual()
    at(clock, f, 0.5)
    assert f.land()[0]
    at(clock, f, 10.0)
    f.manual_command(0, 0, 0, 1)
    f.cf.high_level_commander.land.assert_called_once()
    sent(f).assert_called_once_with(0, 0, 0, 32767)

    f.state = HOLD
    f.failsafe_since = 10.0
    f.kill()
    at(clock, f, 20.0)
    f.manual_command(0, 0, 0, 1)
    f.cf.high_level_commander.land.assert_called_once()


def test_no_manual_before_activation(f):
    for state in (IDLE, TAKEOFF, HOLD, LAND):
        f.state = state
        f.manual_command(0, 0, 0, 1)
    sent(f).assert_not_called()
    f.state = IDLE
    assert not f.manual()[0]


def test_manual_packet_mapping_and_clamp(f):
    assert f.manual()[0]
    sent(f).assert_called_with(0, 0, 0, 32767)
    for vz, expected in [(-2, 0), (-1, 0), (0, 32767), (1, 65534), (2, 65534)]:
        f.manual_command(0.1, -0.2, 0.3, vz)
        args = sent(f).call_args.args
        assert args[-1] == expected
        assert args[:3] == pytest.approx((math.degrees(0.1), math.degrees(-0.2), -math.degrees(0.3)))
    count = sent(f).call_count
    f.manual_command(0, 0, 0, math.nan)
    f.manual_command(math.inf, 0, 0, 0)
    assert sent(f).call_count == count


def test_manual_is_idempotent(f):
    assert f.manual()[0]
    f.cf.reset_mock()
    assert f.manual()[0]
    sent(f).assert_not_called()


def test_parameter_ack_required(f):
    f.cf.param.values['flightmode']['althold'] = 0
    assert not f.manual()[0]
    sent(f).assert_not_called()


def test_land_blocks_commands_before_handoff(f):
    f.manual()
    f.cf.reset_mock()

    def release():
        assert f.state == LAND
        f.manual_command(0, 0, 0, 1)
    f.cf.commander.send_notify_setpoint_stop.side_effect = release
    assert f.land()[0]
    calls = f.cf.mock_calls
    assert calls[0][0] == 'commander.send_notify_setpoint_stop'
    assert calls[1][0] == 'high_level_commander.land'
    f.manual_command(0, 0, 0, 1)
    sent(f).assert_not_called()
    assert not f.manual()[0]
    f._finish_land()
    assert f.state == IDLE
    f.manual_command(0, 0, 0, 1)
    sent(f).assert_not_called()


def test_land_failure_still_blocks_manual(f):
    f.state = MANUAL
    f.cf.high_level_commander.land.side_effect = RuntimeError('link error')
    assert not f.land()[0]
    assert f.state == LAND
    f.manual_command(0, 0, 0, 1)
    sent(f).assert_not_called()


def test_kill_cancels_pending_step_and_manual(f, clock):
    step = Mock()
    f._schedule(1, step)
    f.kill()
    at(clock, f, 2.0)
    step.assert_not_called()
    f.emergency_stop.assert_called_once_with(repeats=5)
    f.manual_command(0, 0, 0, 1)
    assert not f.manual()[0]
    assert not f.land()[0]
    sent(f).assert_not_called()


def test_toggle_repeats_and_handoff_blocks_manual_before_release(f):
    for _ in range(3):
        assert f.toggle_manual() == (True, 'MANUAL')
        f.cf.reset_mock()

        def release():
            assert f.state == HOLD
            f.manual_command(0.1, 0, 0, 1)
        f.cf.commander.send_notify_setpoint_stop.side_effect = release
        assert f.toggle_manual() == (True, 'HOLD')
        sent(f).assert_not_called()
        f.cf.commander.send_stop_setpoint.assert_not_called()
        f.cf.high_level_commander.stop.assert_not_called()
        f.cf.high_level_commander.go_to.assert_called_once_with(0, 0, 0, 0, 2.0, relative=True, linear=False)
        calls = f.cf.mock_calls
        assert calls[0][0] == 'commander.send_notify_setpoint_stop'
        assert calls[1][0] == 'high_level_commander.go_to'
        f.cf.reset_mock()


def test_toggle_ignored_outside_flight_modes(f):
    for state in (IDLE, TAKEOFF, LAND):
        f.state = state
        assert not f.toggle_manual()[0]
    f.state = MANUAL
    f.killed = True
    assert not f.toggle_manual()[0]
    sent(f).assert_not_called()
    f.cf.high_level_commander.go_to.assert_not_called()


def test_land_and_kill_preempt_hold_settling(f):
    f.state = MANUAL
    f.toggle_manual()
    assert f.land()[0]
    assert not f.toggle_manual()[0]
    f.kill()
    assert not f.toggle_manual()[0]
    f.cf.high_level_commander.go_to.assert_called_once()


def test_handoff_error_keeps_manual_blocked(f):
    f.state = MANUAL
    f.cf.high_level_commander.go_to.side_effect = RuntimeError('link error')
    assert not f.toggle_manual()[0]
    f.manual_command(0, 0, 0, 1)
    sent(f).assert_not_called()


def test_reset_kill_returns_to_idle(f):
    f.kill()
    assert f.reset_kill()[0]
    assert f.state == IDLE
    assert not f.killed
    f.cf.platform.send_arming_request.assert_called_with(False)


def test_transitions_are_reported(f):
    f.manual()
    f.on_event.assert_any_call('transition', previous=HOLD, new=MANUAL)


# ---- direct thrust ------------------------------------------------------------------

@pytest.fixture
def direct(clock):
    flight = DirectFlight(Mock(), Config(), Mock(), clock)
    flight.emergency_stop = Mock()
    return flight


def test_direct_commands_need_arming(direct):
    direct.command(0.1, 0.2, 0.3, 30000)
    sent(direct).assert_called_once_with(0, 0, 0, 0)
    assert direct.set_armed(True, 'test')[0]
    direct.command(0.1, 0.2, 0.3, 70000)
    args = sent(direct).call_args.args
    assert args[:3] == pytest.approx((math.degrees(0.1), math.degrees(0.2), -math.degrees(0.3)))
    assert args[3] == 60000
    direct.command(0, 0, 0, math.nan)
    sent(direct).assert_called_with(0, 0, 0, 0)


def test_direct_kill_blocks_arming_and_commands(direct):
    direct.set_armed(True, 'test')
    direct.kill()
    assert not direct.set_armed(True, 'test')[0]
    sent(direct).reset_mock()
    direct.command(0, 0, 0, 30000)
    sent(direct).assert_not_called()
    assert direct.emergency_stop.call_count == 2  # kill, then the ignored command
    assert direct.reset_kill()[0]
    assert not direct.armed


def test_direct_configure_selects_angle_or_rate_mode(clock):
    for body_rate, mode in ((False, 1), (True, 0)):
        flight = DirectFlight(Mock(), Config(use_body_rate=body_rate), Mock(), clock)
        flight.configure()
        flight.cf.param.set_value.assert_any_call('flightmode.althold', 0)
        flight.cf.param.set_value.assert_any_call('flightmode.stabModeRoll', mode)


# ---- thrust mode: safety land through the onboard HLC --------------------------

@pytest.fixture
def safe(clock):
    """Thrust-mode flight with safety_land, armed and streaming commands."""
    flight = DirectFlight(Mock(), Config(use_body_rate=True, safety_land=True), Mock(), clock)
    assert flight.set_armed(True, 'test')[0]
    return flight


def test_safety_land_requires_thrust_mode():
    with pytest.raises(ValueError):
        Config(use_high_level=True, safety_land=True)


def test_safety_land_forces_pid_and_ekf(clock):
    flight = DirectFlight(Mock(), Config(safety_land=True, stabilizer_estimator=3), Mock(), clock)
    flight.configure()
    flight.cf.param.set_value.assert_any_call('stabilizer.estimator', 2)
    flight.cf.param.set_value.assert_any_call('stabilizer.controller', 1)


def test_safety_land_resets_ekf_on_arm(safe):
    safe.cf.param.set_value.assert_called_with('kalman.resetEstimation', '1')


def test_safety_land_hovers_lands_and_disarms(safe, clock):
    hlc = safe.cf.high_level_commander
    assert safe.land() == (True, 'HLC hover, then land')
    safe.cf.commander.send_notify_setpoint_stop.assert_called_once()
    hlc.go_to.assert_called_once_with(0, 0, 0, 0, safe.config.hl_hold_duration,
                                      relative=True, linear=False)
    # cmd_vel no longer reaches the firmware
    safe.cf.commander.send_setpoint.reset_mock()
    safe.command(0.1, 0.1, 0.0, 30000)
    safe.cf.commander.send_setpoint.assert_not_called()

    at(clock, safe, safe.config.hl_hold_duration - 0.01)
    hlc.land.assert_not_called()
    at(clock, safe, safe.config.hl_hold_duration)
    hlc.land.assert_called_once_with(safe.config.hl_land_height, safe.config.hl_land_duration,
                                     yaw=None)
    at(clock, safe, safe.config.hl_hold_duration + safe.config.hl_land_duration + 1.0)
    hlc.stop.assert_called_once()
    safe.cf.platform.send_arming_request.assert_called_with(False)
    assert not safe.armed and not safe.landing


def test_safety_land_refused_when_disabled_disarmed_or_killed(clock, safe):
    plain = DirectFlight(Mock(), Config(), Mock(), clock)
    assert not plain.land()[0]
    disarmed = DirectFlight(Mock(), Config(safety_land=True), Mock(), clock)
    assert not disarmed.land()[0]
    safe.emergency_stop = Mock()
    safe.kill('test')
    assert not safe.land()[0]


def test_kill_during_safety_land_stops_the_hlc(safe, clock):
    safe.emergency_stop = Mock()
    safe.land()
    safe.kill('test')
    safe.cf.high_level_commander.stop.assert_called_once()
    assert not safe.landing
    at(clock, safe, 100.0)  # the scheduled landing never runs
    safe.cf.high_level_commander.land.assert_not_called()


def test_no_arming_while_landing(safe):
    safe.land()
    assert safe.set_armed(True, 'test') == (False, 'cannot arm while landing')
