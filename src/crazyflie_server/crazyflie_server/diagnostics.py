"""Optional session capture for HLC flights. It only observes: it never sends
control commands or writes parameters. See docs/diagnostics.md."""
import json
import os
import queue
import socket
import struct
import threading
import time
import uuid
from pathlib import Path

from cflib.crazyflie.log import LogConfig

# Firmware variables logged per block, all as float (at most six per packet).
BLOCKS = {
    'vertical': ['stateEstimate.z', 'stateEstimate.vz', 'posCtl.targetVZ',
                 'posCtl.VZp', 'posCtl.VZi', 'controller.actuatorThrust'],
    'reference': ['ctrltarget.z', 'ctrltarget.vz', 'ctrltarget.az',
                  'ctrltarget.mode_z', 'posCtl.Zi', 'posCtl.VZd'],
    'context': ['stateEstimate.roll', 'stateEstimate.pitch', 'acc.z',
                'pm.vbat', 'range.zrange', 'supervisor.info'],
    'motors': ['motor.m1', 'motor.m2', 'motor.m3', 'motor.m4',
               'stabilizer.thrust', 'posCtl.VZff'],
    'xy_state': ['stateEstimate.x', 'stateEstimate.y', 'stateEstimate.vx',
                 'stateEstimate.vy', 'ctrltarget.mode_x', 'ctrltarget.mode_y'],
    'xy_control': ['ctrltarget.x', 'ctrltarget.y', 'posCtl.targetVX',
                   'posCtl.targetVY', 'controller.roll', 'controller.pitch'],
    'flow': ['motion.deltaX', 'motion.deltaY', 'motion.squal',
             'motion.shutter', 'motion.motion', 'motion.outlierCount'],
    'xy_imu': ['stateEstimate.yaw', 'gyro.x', 'gyro.y', 'acc.x', 'acc.y', 'motion.std'],
    'xy_uncertainty': ['kalman.varPX', 'kalman.varPY', 'kalman.varX',
                       'kalman.varY', 'posCtl.VXi', 'posCtl.VYi'],
}
# Slowest period (ms) per block; the others use diagnostics_period_ms. With the default
# 20 ms this is 210 log packets/s: 50 Hz vertical, 20 Hz horizontal, 10 Hz context.
MIN_PERIOD_MS = {'context': 100, 'motors': 100, 'xy_state': 50, 'xy_control': 50,
                 'flow': 50, 'xy_imu': 50, 'xy_uncertainty': 100}
# CRTP ports recorded: param, commander, generic setpoint, HLC, platform.
PORTS = (2, 3, 7, 8, 13)


def stamp():
    return dict(unix_ns=time.time_ns(), monotonic_ns=time.monotonic_ns())


def snapshot(flight):
    return {name: getattr(flight, name, None) for name in
            ('state', 'killed', 'armed', 'ready', 'generation', 'failsafe_since')}


class SessionWriter:
    """events.jsonl written by a background thread. emit() never blocks or touches the
    disk: when the queue is full the record is dropped and counted."""

    def __init__(self, root, name, metadata, log=None):
        session = f"{time.strftime('%Y%m%dT%H%M%S')}_{name}_{uuid.uuid4().hex[:12]}"
        self.path = Path(root).expanduser() / session
        self.path.mkdir(parents=True, exist_ok=False)
        self.log = log
        self.queue = queue.Queue(maxsize=20000)
        self.lock = threading.Lock()
        self.sequence = self.dropped = 0
        self.error = None
        self.closed = False
        self.done = threading.Event()
        self.file = (self.path / 'events.jsonl').open('x', buffering=65536)
        metadata = dict(metadata, host=socket.gethostname(), pid=os.getpid(), schema=2, **stamp())
        (self.path / 'metadata.json').write_text(json.dumps(metadata, indent=2))
        self.thread = threading.Thread(target=self._write, daemon=True)
        self.thread.start()

    def emit(self, kind, **data):
        with self.lock:
            if self.closed or self.error:
                return
            self.sequence += 1
            try:
                self.queue.put_nowait(dict(kind=kind, seq=self.sequence, **stamp(), **data))
            except queue.Full:
                self.dropped += 1

    def _write(self):
        try:
            flushed = time.monotonic()
            while not self.done.is_set() or not self.queue.empty():
                try:
                    self.file.write(json.dumps(self.queue.get(timeout=0.1)) + '\n')
                except queue.Empty:
                    pass
                if time.monotonic() - flushed >= 1:  # at most one second is lost on a crash
                    self.file.flush()
                    flushed = time.monotonic()
        except Exception as exc:
            self.error = repr(exc)
            if self.log:
                self.log.error(f'Flight diagnostic writer failed: {self.error}')
        finally:
            self.file.close()

    def close(self):
        with self.lock:
            if self.closed:
                return
            self.closed = True
            self.done.set()
        self.thread.join(timeout=5)
        (self.path / 'summary.json').write_text(json.dumps(dict(
            dropped=self.dropped, error=self.error, last_seq=self.sequence,
            drained=not self.thread.is_alive(), queued=self.queue.qsize()), indent=2))


class FlightDiagnostics:
    """Records telemetry blocks, sent CRTP packets, flight events (state transitions,
    failsafe, service results, link) and the joystick events of one session."""

    def __init__(self, cf, flight, directory, period_ms, metadata, log):
        if period_ms < 10 or period_ms % 10:
            raise ValueError('diagnostics_period_ms must be a positive multiple of 10')
        self.cf = cf
        self.flight = flight
        self.period_ms = period_ms
        self.log = log
        self.started = False
        self.writer = SessionWriter(directory, f"cf{metadata['cf_id']}", metadata, log)
        flight.on_event = self.emit
        cf.packet_sent.add_callback(self.packet)
        cf.param.add_update_callback(
            group='posCtlPid', name='thrustBase',
            cb=lambda name, value: self.emit('parameter_update', name=name, value=value))

    def emit(self, kind, **data):
        try:
            self.writer.emit(kind, state=snapshot(self.flight), **data)
        except Exception:
            pass  # instrumentation must never interrupt a flight command

    def joystick(self, text):
        try:
            self.emit('joystick', source=json.loads(text))
        except Exception as exc:
            self.emit('diagnostic_error', error=repr(exc))

    def packet(self, packet):
        """A packet handed to cflib: NOT proof that the firmware received it."""
        if packet.port not in PORTS:
            return
        try:
            data = dict(port=int(packet.port), channel=int(packet.channel), hex=bytes(packet.data).hex())
            if packet.port == 3 and len(packet.data) == 14:
                roll, pitch, yaw, raw = struct.unpack('<fffH', packet.data)
                data['rpyt_wire'] = dict(roll_deg=roll, pitch_deg=pitch, yaw_rate_deg_s=yaw,
                                         raw_uint16=raw, althold_vz=(raw - 32767) / 32767)
            self.emit('crtp_sent', **data)
        except Exception:
            pass  # runs inside cflib's send lock

    def start(self):
        """Parameter snapshot and telemetry blocks; called once the link is ready."""
        if self.started:
            return
        self.started = True
        self.emit('parameters', values={g: dict(v) for g, v in self.cf.param.values.items()})
        for name, variables in BLOCKS.items():
            try:
                period = max(self.period_ms, MIN_PERIOD_MS.get(name, self.period_ms))
                block = LogConfig('diag_' + name, period)
                available = []
                for variable in variables:
                    if self.cf.log.toc.get_element_by_complete_name(variable) is None:
                        self.emit('missing_variable', variable=variable)
                        self.log.warning(f'Diagnostic variable unavailable: {variable}')
                    else:
                        block.add_variable(variable, 'float')
                        available.append(variable)
                if not available:
                    continue
                self.cf.log.add_config(block)
                block.data_received_cb.add_callback(lambda ts, data, lc: self.emit(
                    'telemetry', block=lc.name, cf_timestamp_ms=ts, values=dict(data)))
                block.error_cb.add_callback(lambda lc, msg: self._log_error(lc.name, msg))
                block.started_cb.add_callback(
                    lambda lc, started: self.emit('log_started', block=lc.name, started=started))
                block.start()
                self.emit('log_requested', block=block.name, period_ms=period, variables=available)
            except Exception as exc:
                self._log_error(name, repr(exc))

    def _log_error(self, name, message):
        self.emit('log_error', block=name, error=message)
        self.log.warning(f'Diagnostic log {name}: {message}')

    def close(self):
        try:
            self.writer.close()
        except Exception as exc:
            self.log.error(f'Diagnostic close failed: {exc}')
