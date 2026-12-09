"""
Tests for the water surface plot: the probe's samples and the running wave's height in the page
update, the Zero probe button's air temperature and zero, and both only for a wavemaker.

The node is built for real; nothing is served and nothing else runs. Needs the workspace
sourced (rig_interfaces, nav2_msgs, wave_probe_interfaces).

    cd ~/ros_ws/src/hydrolab_rigs
    python3 -m pytest rig_web/test/test_web_surface.py -v
"""

import importlib.util
import json
import math
import os
import pathlib
import threading

import pytest

os.environ.setdefault('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
os.environ['ROS_DOMAIN_ID'] = str(100 + os.getpid() % 100)  # never the lab's domain

rclpy = pytest.importorskip('rclpy')
import rclpy.executors  # noqa: E402

SCRIPT = pathlib.Path(__file__).resolve().parents[1] / 'scripts' / 'web_server.py'
_spec = importlib.util.spec_from_file_location('web_server', SCRIPT)
web_server = importlib.util.module_from_spec(_spec)
try:
    _spec.loader.exec_module(web_server)
except ModuleNotFoundError as error:  # rig_interfaces, nav2_msgs or wave_probe_interfaces
    pytest.skip(f'workspace not sourced: {error}', allow_module_level=True)

SurfaceElevation = web_server.SurfaceElevation


def make_node(rig):
    rclpy.init(args=['web', '--ros-args', '-p', 'idle_timeout_s:=0.0', '-p', f'rig:={rig}'])
    return web_server.WebNode()


@pytest.fixture
def wavemaker():
    node = make_node('wavemaker')
    yield node
    node.destroy_node()
    rclpy.try_shutdown()


@pytest.fixture
def oscillator():
    node = make_node('oscillator')
    yield node
    node.destroy_node()
    rclpy.try_shutdown()


def subscribed_topics(node):
    return {subscription.topic_name for subscription in node.subscriptions}


def test_the_wavemaker_has_the_surface_plot(wavemaker):
    assert wavemaker.texts['surface_card'] is True
    assert '/surface_elevation' in subscribed_topics(wavemaker)


def test_the_oscillator_has_no_surface_plot(oscillator):
    assert oscillator.texts['surface_card'] is False
    assert not any(topic.endswith('surface_elevation') for topic in subscribed_topics(oscillator))


def test_probe_samples_reach_the_page_and_nan_is_null(wavemaker):
    for value in (0.012, math.nan, -0.008):
        wavemaker._on_surface(SurfaceElevation(surface_elevation=value))
    update, last_sample, _ = wavemaker.snapshot(0, 0)
    assert [(kind, value) for _, kind, value in update['samples']] == [
        ('probe', 0.012), ('probe', None), ('probe', -0.008)]
    assert last_sample == 3
    json.dumps(update, allow_nan=False)  # NaN would make the page's JSON.parse fail


def test_wave_height_only_while_the_bridge_runs_a_wave(wavemaker):
    assert wavemaker.snapshot(0, 0)[0]['wave_height'] is None
    wavemaker._on_message(web_server.String(
        data='Starting wave: height 0.0500 m, period 1.500 s'))
    for state, expected in (('running', 0.05), ('stopping', 0.05), ('idle', None)):
        wavemaker._on_state(web_server.String(data=state))
        assert wavemaker.snapshot(0, 0)[0]['wave_height'] == expected, state


def test_probe_samples_are_not_motion(wavemaker):
    # Only setpoints count against the idle timeout: a probe left running is not a wave.
    before = wavemaker._last_activity
    wavemaker._on_surface(SurfaceElevation(surface_elevation=0.01))
    assert wavemaker._last_activity == before


@pytest.fixture
def probe(wavemaker, monkeypatch):
    """A stand-in for wave_probe_node: air_temp_c with the real node's range, and a
    zero_measurement that answers at once. Spun with the web node; returns its calls."""
    from rcl_interfaces.msg import SetParametersResult
    monkeypatch.setattr(web_server, 'ZERO_DURATION_S', 0.5)
    calls = []

    def answer(request, response):
        calls.append(('zero', request.duration))
        response.success = True
        response.message = 'zero: 0.3445 m, std 0.3 mm, 10 used, 0 rejected (0.5 s)'
        return response

    def on_set(params):
        for param in params:
            if not -10.0 <= param.value <= 50.0:
                return SetParametersResult(successful=False,
                                           reason='air_temp_c must be (-10.0, 50.0) °C')
            calls.append(('air_temp_c', param.value))
        return SetParametersResult(successful=True)

    node = rclpy.create_node(web_server.PROBE_NODE)
    node.declare_parameter('air_temp_c', 20.3)
    node.add_on_set_parameters_callback(on_set)
    node.create_service(web_server.ZeroMeasurement, 'zero_measurement', answer)
    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(wavemaker)
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    wavemaker._on_state(web_server.String(data='idle'))
    yield calls
    executor.shutdown()
    node.destroy_node()


def test_zero_sets_the_air_temperature_then_zeroes(wavemaker, probe):
    assert wavemaker.zero_probe(21.5) == (
        True, 'air_temp_c 21.5 °C; zero: 0.3445 m, std 0.3 mm, 10 used, 0 rejected (0.5 s)')
    assert probe == [('air_temp_c', 21.5), ('zero', 0.5)]


def test_zero_not_taken_when_the_probe_refuses_the_temperature(wavemaker, probe):
    ok, message = wavemaker.zero_probe(60.0)
    assert not ok and message == 'Air temperature refused: air_temp_c must be (-10.0, 50.0) °C'
    assert probe == []


def test_zero_refused_while_the_bridge_runs_a_wave(wavemaker):
    wavemaker._on_state(web_server.String(data='running'))
    ok, message = wavemaker.zero_probe(20.0)
    assert not ok and 'still water' in message


def test_zero_without_the_probe_says_so(wavemaker):
    wavemaker._on_state(web_server.String(data='idle'))
    ok, message = wavemaker.zero_probe(20.0)
    assert not ok and 'probe@' in message


def test_the_oscillator_has_no_zero(oscillator):
    ok, message = oscillator.zero_probe(20.0)
    assert not ok and 'no probe' in message
