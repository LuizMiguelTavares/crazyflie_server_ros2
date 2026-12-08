"""ROS 2 wiring of the server per mode, with cflib mocked: no radio is touched."""
from pathlib import Path
from unittest.mock import patch

import pytest
import rclpy

from crazyflie_server import server_node
from crazyflie_server.flight import DirectFlight, HighLevelFlight

CONFIG = Path(__file__).resolve().parents[1] / 'config' / 'server.yaml'


@pytest.fixture
def start(tmp_path):
    nodes = []

    def start(*params):
        args = ['--ros-args', '--params-file', str(CONFIG),
                '-p', f'diagnostics_directory:={tmp_path}']
        for param in params:
            args += ['-p', param]
        rclpy.init(args=args)
        with patch.object(server_node, 'Crazyflie'), patch.object(server_node.cflib.crtp, 'init_drivers'):
            nodes.append(server_node.ServerNode())
        return nodes[-1]

    yield start
    for node in nodes:
        node.destroy_node()
    rclpy.try_shutdown()


def services(node):
    return {name for name, _ in node.get_service_names_and_types()}


def subscriptions(node):
    return {name for name, _ in node.get_subscriber_names_and_types_by_node(node.get_name(), '/')}


def test_thrust_mode(start):
    node = start()
    drone, = node.drones
    assert isinstance(drone.flight, DirectFlight)
    assert {'/cf7/arm', '/cf7/kill', '/cf7/reset_kill', '/kill_all'} <= services(node)
    assert '/cf7/takeoff' not in services(node)
    assert '/cf7/cmd_vel' in subscriptions(node)
    drone.cf.open_link.assert_called_once_with('radio://0/20/2M/E7E7E7E707')
    drone.cf.commander.send_setpoint.assert_called_once_with(0, 0, 0, 0)


def test_high_level_manual_mode_with_per_drone_override(start, tmp_path):
    node = start('ids:=[7, 8]', 'use_high_level:=true', 'manual_z_velocity:=true',
                 'cf7.thrust_base_override:=28000')
    cf7, cf8 = node.drones
    assert isinstance(cf7.flight, HighLevelFlight)
    assert (cf7.config.thrust_base_override, cf8.config.thrust_base_override) == (28000, 0)
    assert {'/cf7/takeoff', '/cf7/land', '/cf7/manual', '/cf7/toggle_manual',
            '/cf8/toggle_manual'} <= services(node)
    assert {'/cf7/cmd_vel', '/cf7/diagnostics/events'} <= subscriptions(node)
    assert cf7.diagnostics and len(list(tmp_path.iterdir())) == 2  # one session per drone
    cf7.cf.commander.send_setpoint.assert_not_called()
    for drone in node.drones:
        drone.diagnostics.close()


def test_uri_comes_from_the_per_drone_parameter(start):
    node = start('ids:=[3]', 'cf3.uri:=radio://1/90/2M/E7E7E7E7AA')
    node.drones[0].cf.open_link.assert_called_once_with('radio://1/90/2M/E7E7E7E7AA')


@pytest.mark.parametrize('param, error', [
    ('manual_z_velocity:=true', 'manual_z_velocity requires use_high_level'),
    ('ids:=[10]', r'cf10\.uri is not set'),
    ('uri:=radio://0/20/2M/E7E7E7E707', 'uri is per drone'),
])
def test_invalid_configuration_is_rejected(start, param, error):
    with pytest.raises(ValueError, match=error):
        start(param)
