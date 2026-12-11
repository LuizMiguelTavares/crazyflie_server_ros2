"""ROS 2 server: one cflib link per Crazyflie, each exposed under /cf{id}."""
import math
import re
import time
from collections import namedtuple
from dataclasses import asdict, fields

import cflib.crtp
import rclpy
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
from geometry_msgs.msg import Twist, Vector3Stamped
from sensor_msgs.msg import JointState
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import SetBool, Trigger

from .diagnostics import FlightDiagnostics
from .flight import Config, DirectFlight, HighLevelFlight

# A firmware log published as Vector3Stamped: one variable goes in vector.z, three in
# x/y/z, each multiplied by its scale (SI units and ROS axes).
Stream = namedtuple('Stream', 'topic variables scales period_ms kind', defaults=(16, 'float'))
D2R = math.pi / 180
G = 9.81
RANGE = Stream('crazyflieZRange', ('range.zrange',), (0.001,), 33)
TELEMETRY = {  # Config flag -> stream
    'pos_LOG': Stream('crazyfliePos', ('stateEstimate.x', 'stateEstimate.y', 'stateEstimate.z'),
                      (1, 1, 1)),
    'vel_LOG': Stream('crazyflieVel', ('stateEstimate.vx', 'stateEstimate.vy', 'stateEstimate.vz'),
                      (1, 1, 1)),
    'ang_LOG': Stream('crazyflieAng', ('stateEstimate.roll', 'stateEstimate.pitch', 'stateEstimate.yaw'),
                      (D2R, -D2R, D2R)),
    'thrust_LOG': Stream('crazyflieThrust', ('stabilizer.thrust',), (1,)),
    'acc_LOG': Stream('crazyflieAcc', ('acc.x', 'acc.y', 'acc.z'), (-G, -G, -G)),
    'gyro_raw_LOG': Stream('crazyflieRawAngRate', ('gyro.xRaw', 'gyro.yRaw', 'gyro.zRaw'),
                           (0.001065,) * 3, kind='int16_t'),
    'gyro_LOG': Stream('crazyflieAngRate', ('gyro.x', 'gyro.y', 'gyro.z'), (D2R,) * 3),
}
EVENTS_QOS = QoSProfile(depth=200, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class Drone:
    """One Crazyflie: cflib link, flight logic and its /cf{id} topics and services."""

    def __init__(self, node, cf_id, config):
        self.node = node
        self.cf_id = cf_id
        self.config = config
        self.ns = f'/cf{cf_id}'
        self.log = node.get_logger().get_child(f'cf{cf_id}')
        self.cf = Crazyflie()
        flight_class = HighLevelFlight if config.use_high_level else DirectFlight
        self.flight = flight_class(self.cf, config, self.log)
        self.diagnostics = self._start_diagnostics()
        self.configure_at = None
        self.started_logs = set()
        # Created before the link opens, so that every setpoint is recorded in cmd_sent.
        self.time_sync = self._create_time_sync()

        self.cf.connected.add_callback(self._connected)
        self.cf.disconnected.add_callback(self._disconnected)
        self.cf.connection_failed.add_callback(lambda uri, msg: self._link_error('connection failed', msg))
        self.cf.connection_lost.add_callback(lambda uri, msg: self._link_error('connection lost', msg))
        if config.use_high_level:
            self.cf.fully_connected.add_callback(self._fully_connected)
        self._create_interface()

        self.cf.open_link(config.uri)
        if not config.use_high_level:
            self.cf.commander.send_setpoint(0, 0, 0, 0)  # unlock the startup thrust protection

    # ---- ROS interface --------------------------------------------------------

    def _create_interface(self):
        node, config, flight = self.node, self.config, self.flight
        self._trigger('kill', self._kill)
        self._trigger('reset_kill', flight.reset_kill)
        if config.use_high_level:
            self._trigger('takeoff', flight.takeoff)
            self._trigger('land', flight.land)
            if config.manual_z_velocity:
                self._trigger('manual', flight.manual)
                self._trigger('toggle_manual', flight.toggle_manual)
                self._on_cmd_vel(flight.manual_command)
        else:
            self._on_cmd_vel(flight.command)
            node.create_service(SetBool, f'{self.ns}/arm', self._arm)
            self.log.info(f'thrust mode: call {self.ns}/arm, then publish {self.ns}/cmd_vel')
            if config.safety_land:
                self._trigger('land', flight.land)
                self.log.info(f'safety_land: {self.ns}/land hovers and lands with the onboard HLC')

        self.streams = [RANGE] + [s for flag, s in TELEMETRY.items() if getattr(config, flag)]
        self.vector_publishers = {s.topic: self._publisher(Vector3Stamped, s.topic) for s in self.streams}
        self.pub_is_flying = self._publisher(Bool, 'crazyflieIsFlying')
        self.pub_can_fly = self._publisher(Bool, 'crazyflieCanFly')
        self.pub_battery_voltage = self._publisher(Float32, 'crazyflieBatteryVoltage')
        self.pub_battery_level = self._publisher(Float32, 'crazyflieBatteryLevel')
        if config.motors_LOG:
            self.pub_motors = self._publisher(JointState, 'motors')
            self.pub_motor_rpm = self._publisher(JointState, 'motorRpm')

    def _publisher(self, kind, topic):
        return self.node.create_publisher(kind, f'{self.ns}/{topic}', 10)

    def _trigger(self, name, action):
        def callback(_, response):
            response.success, response.message = action()
            self._event('service', name=name, success=response.success, message=response.message)
            return response
        self.node.create_service(Trigger, f'{self.ns}/{name}', callback)

    def _on_cmd_vel(self, handler):
        """cmd_vel: angular.x roll, angular.y pitch, angular.z yaw rate, linear.z thrust or vz."""
        self.node.create_subscription(
            Twist, f'{self.ns}/cmd_vel',
            lambda m: handler(m.angular.x, m.angular.y, m.angular.z, m.linear.z),
            qos_profile_sensor_data)

    def _kill(self):
        self.flight.kill('service')
        return True, 'kill active'

    def _arm(self, request, response):
        response.success, response.message = self.flight.set_armed(request.data, 'service')
        return response

    # ---- link -------------------------------------------------------------------

    def _connected(self, uri):
        self.log.info(f'connected on {uri}')
        self._event('link', status='connected')
        if not self.config.use_high_level:
            self.configure_at = time.monotonic() + 2.0  # see tick()

    def _fully_connected(self, uri):
        self.flight.configure()
        self._start_logs()
        self._start_time_sync()

    def _disconnected(self, uri):
        if self.config.use_high_level:
            self.flight.on_disconnected()
        if self.time_sync:
            self.time_sync.reset()  # the drone may come back after a reboot, with a new clock
        self._event('link', status='disconnected')
        self.log.info('disconnected')

    def _link_error(self, what, message):
        self._event('link', status=what, message=message)
        self.log.error(f'{what}: {message}')

    def tick(self):
        self.flight.tick()
        if self.configure_at is not None and time.monotonic() >= self.configure_at:
            self.configure_at = None
            self.flight.configure()
            self._start_logs()
            self._start_time_sync()
        if self.time_sync:
            self.time_sync.tick()

    # ---- clock sync (optional, package crazyflie_timesync) --------------------------

    def _create_time_sync(self):
        if not self.config.time_sync:
            return None
        try:
            from crazyflie_timesync.ros_bridge import TimeSyncRosBridge
        except ImportError as exc:
            raise SystemExit(f'time_sync needs the crazyflie_timesync package '
                             f'(crazyflie_estimation): {exc}')
        return TimeSyncRosBridge(self.node, self.ns, self.cf, frame_id=f'cf{self.cf_id}')

    def _start_time_sync(self):
        if self.time_sync:
            self.time_sync.start(self.config.time_sync_imu_filtered)

    # ---- telemetry ----------------------------------------------------------------

    def _start_logs(self):
        if self.diagnostics:
            self.diagnostics.start()
        self._log('Supervisor', 1000, [('supervisor.info', 'uint16_t')], self._supervisor)
        self._log('Battery', 1000, [('pm.vbat', 'float'), ('pm.batteryLevel', 'int8_t')], self._battery)
        for s in self.streams:
            self._log(s.topic, s.period_ms, [(v, s.kind) for v in s.variables],
                      lambda data, s=s: self._publish_vector(s, data))
        if self.config.motors_LOG:
            # 4 x uint16 + 4 x int32 = 24 bytes: one log packet (26 bytes max)
            outputs = [(f'motor.m{index}', 'uint16_t') for index in range(1, 5)]
            requests = [(f'motor.m{index}req', 'int32_t') for index in range(1, 5)]
            self._log('Motors', 10, outputs + requests, self._publish_motors)
            speeds = [(f'motor.m{index}_rpm', 'uint16_t') for index in range(1, 5)]
            self._log('MotorRpm', 20, speeds, self._publish_motor_rpm)

    def _log(self, name, period_ms, variables, callback):
        config = LogConfig(name, period_ms)
        for variable, kind in variables:
            config.add_variable(variable, kind)

        def received(_timestamp, data, _config):
            if name not in self.started_logs:
                self.started_logs.add(name)
                self.log.info(f'{name} log started')
            callback(data)
        try:
            self.cf.log.add_config(config)
            config.data_received_cb.add_callback(received)
            config.error_cb.add_callback(lambda conf, msg: self.log.error(f'log {conf.name}: {msg}'))
            config.start()
        except KeyError as exc:
            self.log.warning(f'log {name}: {exc}')

    def _supervisor(self, data):
        info = data['supervisor.info']
        self.pub_can_fly.publish(Bool(data=bool(info >> 3 & 1)))
        self.pub_is_flying.publish(Bool(data=bool(info >> 4 & 1)))

    def _battery(self, data):
        self.pub_battery_voltage.publish(Float32(data=float(data['pm.vbat'])))
        self.pub_battery_level.publish(Float32(data=float(data['pm.batteryLevel'])))

    def _publish_motors(self, data):
        msg = JointState()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.name = ['m1', 'm2', 'm3', 'm4']
        msg.position = [float(data[f'motor.m{index}']) for index in range(1, 5)]
        msg.effort = [float(data[f'motor.m{index}req']) for index in range(1, 5)]
        self.pub_motors.publish(msg)

    def _publish_motor_rpm(self, data):
        msg = JointState()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.name = ['m1', 'm2', 'm3', 'm4']
        msg.velocity = [float(data[f'motor.m{index}_rpm']) for index in range(1, 5)]
        self.pub_motor_rpm.publish(msg)

    def _publish_vector(self, stream, data):
        values = [float(data[v] * k) for v, k in zip(stream.variables, stream.scales)]
        msg = Vector3Stamped()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.vector.x, msg.vector.y, msg.vector.z = values if len(values) == 3 else (0.0, 0.0, values[0])
        self.vector_publishers[stream.topic].publish(msg)

    # ---- diagnostics ----------------------------------------------------------------

    def _start_diagnostics(self):
        config = self.config
        if not (config.use_high_level and config.diagnostics_enabled):
            return None
        try:
            diagnostics = FlightDiagnostics(
                self.cf, self.flight, config.diagnostics_directory, config.diagnostics_period_ms,
                dict(cf_id=self.cf_id, config=asdict(config)), self.log)
        except Exception as exc:
            self.log.error(f'Flight diagnostics unavailable: {exc}')
            return None
        # Joystick events from the xbox node of this drone.
        self.node.create_subscription(String, f'{self.ns}/diagnostics/events',
                                      lambda msg: diagnostics.joystick(msg.data), EVENTS_QOS)
        self.log.info(f'Flight diagnostics: {diagnostics.writer.path}')
        return diagnostics

    def _event(self, kind, **data):
        if self.diagnostics:
            self.diagnostics.emit(kind, **data)

    def close(self):
        if self.time_sync:
            self.time_sync.stop()
        self.flight.close()
        if self.diagnostics:
            self.diagnostics.close()


def load_configs(node):
    """Config per Crazyflie id: the global parameters, overridden by cf{id}.<name>.
    Every id needs its own cf{id}.uri."""
    params = {name: p.value for name, p in node.get_parameters_by_prefix('').items()}
    params.pop('use_sim_time', None)
    ids = params.pop('ids', [])
    ids = [ids] if isinstance(ids, int) else [int(i) for i in ids]
    known = {f.name for f in fields(Config)}
    for name in sorted(params):
        if name not in known and not re.fullmatch(r'cf\d+\..+', name):
            node.get_logger().warning(f'unknown parameter {name} ignored')
    if 'uri' in params:
        raise ValueError('uri is per drone: set cf<id>.uri')
    common = {k: v for k, v in params.items() if k in known}
    configs = {}
    for cf_id in ids:
        prefix = f'cf{cf_id}.'
        overrides = {k[len(prefix):]: v for k, v in params.items() if k.startswith(prefix)}
        if not overrides.get('uri'):
            raise ValueError(f'cf{cf_id}.uri is not set in config/server.yaml')
        configs[cf_id] = Config(**{**common, **overrides})
    return configs


class ServerNode(Node):
    def __init__(self):
        super().__init__('crazyflie_server', automatically_declare_parameters_from_overrides=True)
        configs = load_configs(self)
        if not configs:
            raise SystemExit('parameter ids is empty')
        cflib.crtp.init_drivers()
        self.drones = [Drone(self, cf_id, config) for cf_id, config in configs.items()]
        self.create_service(Trigger, '/kill_all', self._kill_all)
        self.create_timer(0.02, self._tick)

    def _kill_all(self, _, response):
        for drone in self.drones:
            drone.flight.kill('kill_all')
        response.success, response.message = True, 'kill active for all Crazyflies'
        return response

    def _tick(self):
        for drone in self.drones:
            drone.tick()

    def close(self):
        self.get_logger().info('Shutting down links...')
        for drone in self.drones:
            drone.close()
        time.sleep(0.2)  # let the cflib threads finish


def main():
    rclpy.init()
    node = ServerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()
