"""Xbox controller -> cmd_vel and flight services of one Crazyflie (HLC manual mode).

Runs in the /cf{id} namespace. A toggles HOLD <-> MANUAL, B lands, X kills (priority
X > B > A). cmd_vel is published only while the server has confirmed MANUAL.
"""
import json
import math
import socket
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Joy
from std_msgs.msg import String
from std_srvs.srv import Trigger

ACTIONS = ('kill', 'land', 'toggle')  # by priority
SERVICES = {'kill': 'kill', 'land': 'land', 'toggle': 'toggle_manual'}


class XboxNode(Node):
    def __init__(self):
        super().__init__('xbox', automatically_declare_parameters_from_overrides=True)

        def param(name):
            return self.get_parameter(name).value

        self.deadzone = float(param('deadzone'))
        self.limits = {'roll': math.radians(param('max_roll_deg')),
                       'pitch': math.radians(param('max_pitch_deg')),
                       'yaw': math.radians(param('max_yaw_rate_deg_s')),
                       'vz': float(param('max_vz_m_s'))}
        self.axes = {name: tuple(int(v) for v in param(f'axes.{name}')) for name in self.limits}
        self.buttons = {action: int(param(f'buttons.{action}')) for action in ACTIONS}
        rate = float(param('publish_rate'))
        if (not 0 <= self.deadzone < 1 or not math.isfinite(rate) or rate <= 0
                or any(not math.isfinite(v) or v <= 0 for v in self.limits.values())
                or self.limits['vz'] > 1):
            raise ValueError('Invalid joystick deadzone, rate or limits (vz must be <= 1 m/s)')
        if any(index < 0 or sign not in (-1, 1) for index, sign in self.axes.values()):
            raise ValueError('Axes must be [index >= 0, sign -1 or 1]')
        if any(index < 0 for index in self.buttons.values()):
            raise ValueError('Button indices must be nonnegative')

        self.manual = False  # publish cmd_vel only when the server confirmed MANUAL
        self.toggle_pending = False
        self.generation = 0  # a newer button press makes older replies stale
        self.previous_buttons = set()
        self.command = Twist()
        self.event_seq = 0
        self.events = None
        if param('diagnostics_enabled'):
            self.events = self.create_publisher(
                String, 'diagnostics/events',
                QoSProfile(depth=200, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.emit('configuration', deadzone=self.deadzone, limits=self.limits, axes=self.axes,
                  buttons=self.buttons, publish_rate=rate, host=socket.gethostname())

        self.trigger_clients = {a: self.create_client(Trigger, s) for a, s in SERVICES.items()}
        self.publisher = self.create_publisher(Twist, 'cmd_vel', 1)
        self.create_subscription(Joy, '/joy', self.on_joy, 1)
        self.create_timer(1.0 / rate, self.publish)

    def axis_value(self, msg, name):
        index, sign = self.axes[name]
        if index >= len(msg.axes):
            raise ValueError('Joystick axis mapping does not match /joy')
        value = float(msg.axes[index])
        if not math.isfinite(value):
            raise ValueError('Non-finite joystick axis')
        value = max(-1.0, min(1.0, value))
        if abs(value) <= self.deadzone:
            value = 0.0
        return value * sign * self.limits[name]

    def on_joy(self, msg):
        pressed = {i for i, value in enumerate(msg.buttons) if value}
        edges = pressed - self.previous_buttons
        self.previous_buttons = pressed
        if edges:
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self.emit('button_edges', indices=sorted(edges), buttons=list(msg.buttons),
                      axes=list(msg.axes), joy_stamp=stamp)
        # Priority applies even when several buttons rise in one Joy message.
        action = next((a for a in ACTIONS if self.buttons[a] in edges), None)
        try:
            command = Twist()
            command.angular.x = self.axis_value(msg, 'roll')
            command.angular.y = self.axis_value(msg, 'pitch')
            command.angular.z = self.axis_value(msg, 'yaw')
            command.linear.z = self.axis_value(msg, 'vz')
            self.command = command
        except ValueError as exc:
            self.command = Twist()
            self.get_logger().warning(str(exc), throttle_duration_sec=1.0)
            if action == 'toggle':
                action = None
        if action == 'toggle' and self.toggle_pending:
            action = None
        if action:
            self.generation += 1
            self.manual = False  # stop publishing until the server confirms MANUAL again
            self.request(action, self.generation)

    def request(self, action, generation):
        client = self.trigger_clients[action]
        if not client.service_is_ready():
            self.get_logger().error(f'{action} service unavailable')
            return
        self.toggle_pending = self.toggle_pending or action == 'toggle'
        self.emit('request', action=action, generation=generation)
        future = client.call_async(Trigger.Request())
        future.add_done_callback(lambda f: self.on_reply(action, generation, f))

    def on_reply(self, action, generation, future):
        if action == 'toggle':
            self.toggle_pending = False
        try:
            result = future.result()
        except Exception as exc:
            self.get_logger().error(f'{action} service failed: {exc}')
            return
        if action == 'toggle' and generation == self.generation:
            self.manual = result.success and result.message == 'MANUAL'
        if not result.success:
            self.get_logger().warning(f'{action} rejected: {result.message}')
        self.emit('reply', action=action, generation=generation,
                  success=result.success, message=result.message)

    def publish(self):
        if self.manual:
            self.publisher.publish(self.command)

    def emit(self, kind, **data):
        """Diagnostic event, recorded by the server in its current session."""
        if not self.events:
            return
        self.event_seq += 1
        state = dict(manual=self.manual, generation=self.generation, toggle_pending=self.toggle_pending)
        self.events.publish(String(data=json.dumps(dict(
            kind=kind, source_seq=self.event_seq, unix_ns=time.time_ns(),
            monotonic_ns=time.monotonic_ns(), state=state, **data))))


def main():
    rclpy.init()
    node = XboxNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
