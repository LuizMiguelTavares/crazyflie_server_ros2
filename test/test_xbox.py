"""Xbox button priorities and MANUAL confirmation (needs ROS 2 messages, no running ROS)."""
import math
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

from crazyflie_server.xbox_node import XboxNode


def reply(success, message):
    return NS(success=success, message=message)


class Client:
    """Trigger client; replies immediately unless `hold` keeps the call pending."""

    def __init__(self, result, hold=False):
        self.result, self.hold, self.calls = result, hold, 0

    def service_is_ready(self):
        return True

    def call_async(self, _):
        self.calls += 1
        future = Mock()
        future.result.return_value = self.result
        future.add_done_callback.side_effect = (lambda cb: None) if self.hold else (lambda cb: cb(future))
        return future


@pytest.fixture
def x():
    node = XboxNode.__new__(XboxNode)
    node.manual = False
    node.toggle_pending = False
    node.generation = 0
    node.previous_buttons = set()
    node.command = None
    node.deadzone = 0.1
    node.axes = {name: (i, 1) for i, name in enumerate(('roll', 'pitch', 'yaw', 'vz'))}
    node.buttons = {'toggle': 0, 'land': 1, 'kill': 2}
    node.limits = dict(roll=math.radians(10), pitch=math.radians(10), yaw=math.radians(30), vz=1)
    node.publisher = Mock()
    node.events = None
    node.get_logger = Mock()
    node.trigger_clients = {a: Client(reply(True, 'MANUAL')) for a in node.buttons}
    return node


def joy(buttons, axes=(0, 0, 0, 0)):
    return NS(buttons=list(buttons), axes=list(axes), header=NS(stamp=NS(sec=0, nanosec=0)))


def test_no_publish_until_successful_manual(x):
    x.publish()
    x.publisher.publish.assert_not_called()
    x.on_joy(joy([1, 0, 0]))
    x.publish()
    x.publisher.publish.assert_called_once()


def test_late_manual_reply_does_not_reenable(x):
    x.trigger_clients['toggle'] = Client(reply(True, 'MANUAL'), hold=True)
    x.on_joy(joy([1, 0, 0]))
    future = x.trigger_clients['toggle']
    x.on_joy(joy([0, 0, 0]))
    x.on_joy(joy([0, 1, 0]))  # B while A is still pending
    x.on_reply('toggle', 1, NS(result=lambda: reply(True, 'MANUAL')))
    assert not x.manual
    assert not x.toggle_pending
    assert future.calls == 1


def test_edges_priority_deadzone_and_limits(x):
    msg = joy([1, 0, 0], axes=[0.05, 1, -1, 1])
    x.on_joy(msg)
    x.on_joy(msg)
    assert x.trigger_clients['toggle'].calls == 1
    assert x.command.angular.x == 0
    assert x.command.angular.y == pytest.approx(math.radians(10))
    assert x.command.angular.z == pytest.approx(-math.radians(30))
    assert x.command.linear.z == 1
    x.on_joy(joy([0, 0, 0], msg.axes))
    x.on_joy(joy([1, 1, 1], msg.axes))
    assert x.trigger_clients['kill'].calls == 1
    assert x.trigger_clients['land'].calls == 0
    assert not x.manual


def test_hold_reply_stops_publication(x):
    x.trigger_clients['toggle'] = Client(reply(True, 'HOLD'))
    x.manual = True
    x.on_joy(joy([1, 0, 0]))
    x.publish()
    assert not x.manual
    x.publisher.publish.assert_not_called()


def test_pending_toggle_does_not_block_land_or_allow_duplicate_a(x):
    for name in x.trigger_clients:
        x.trigger_clients[name] = Client(reply(True, 'MANUAL'), hold=True)
    x.manual = True
    x.on_joy(joy([1, 0, 0]))
    assert not x.manual
    assert x.toggle_pending
    x.on_joy(joy([0, 0, 0]))
    x.on_joy(joy([1, 0, 0]))
    assert x.trigger_clients['toggle'].calls == 1
    x.on_joy(joy([1, 1, 0]))
    assert x.trigger_clients['land'].calls == 1


def test_bad_axis_mapping_sends_zero_and_drops_toggle(x):
    x.on_joy(NS(buttons=[1, 0, 0], axes=[0, 0], header=NS(stamp=NS(sec=0, nanosec=0))))
    assert x.command.linear.z == 0
    assert x.trigger_clients['toggle'].calls == 0
