"""Session writer and telemetry configuration of the diagnostics."""
import json
import queue
import struct
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

from crazyflie_server import diagnostics as diag


def test_sessions_unique_and_drained(tmp_path):
    first = diag.SessionWriter(tmp_path, 'cf7', {})
    second = diag.SessionWriter(tmp_path, 'cf7', {})
    assert first.path != second.path
    for i in range(100):
        first.emit('sample', value=i)
    first.close()
    first.close()
    second.close()
    records = [json.loads(line) for line in (first.path / 'events.jsonl').read_text().splitlines()]
    assert [r['value'] for r in records] == list(range(100))
    assert [r['seq'] for r in records] == list(range(1, 101))
    assert all('monotonic_ns' in r and 'unix_ns' in r for r in records)
    assert json.loads((first.path / 'summary.json').read_text())['drained']


def test_overflow_drops_without_blocking(tmp_path):
    writer = diag.SessionWriter(tmp_path, 'cf7', {})
    original = writer.queue.put_nowait
    writer.queue.put_nowait = Mock(side_effect=queue.Full)
    writer.emit('sample')
    writer.queue.put_nowait = original
    writer.close()
    assert json.loads((writer.path / 'summary.json').read_text())['dropped'] == 1


def capture():
    d = diag.FlightDiagnostics.__new__(diag.FlightDiagnostics)
    d.writer = Mock()
    d.flight = NS(state='MANUAL')
    d.log = Mock()
    d.started = False
    d.period_ms = 20
    return d


def test_wire_packet_decoding_is_observational():
    d = capture()
    packet = NS(port=3, channel=0, data=struct.pack('<fffH', 1, -2, 3, 32767))
    original = packet.data
    d.packet(packet)
    fields = d.writer.emit.call_args.kwargs
    assert fields['rpyt_wire']['althold_vz'] == 0
    assert fields['hex'] == original.hex()
    assert fields['state']['state'] == 'MANUAL'
    assert packet.data == original
    d.writer.emit.side_effect = OSError('disk')
    d.packet(packet)  # never raises into cflib's send lock


def test_log_budget_and_requests():
    configs = []

    class Log:
        def __init__(self, name, period):
            self.name, self.period, self.variables = name, period, []
            self.data_received_cb, self.error_cb, self.started_cb, self.start = Mock(), Mock(), Mock(), Mock()
            configs.append(self)

        def add_variable(self, name, kind):
            self.variables.append(name)

    d = capture()
    d.cf = Mock()
    d.cf.param.values = {}
    with patch.object(diag, 'LogConfig', Log):
        d.start()
    assert len(configs) == 9
    assert all(len(c.variables) <= 6 for c in configs)
    assert sum(1000 / c.period for c in configs) == 210
    periods = {c.name: c.period for c in configs}
    assert periods['diag_vertical'] == 20
    assert periods['diag_flow'] == 50
    assert periods['diag_xy_uncertainty'] == 100
    requested = [c for c in d.writer.emit.call_args_list if c.args[0] == 'log_requested']
    assert len(requested) == 9
    assert all(c.kwargs['period_ms'] == periods[c.kwargs['block']] for c in requested)
