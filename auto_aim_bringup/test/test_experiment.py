"""Exercise live tuning, kinematic diagnostics and the real launch with a PTY MCU."""
import math
import os
from pathlib import Path
import pty
import runpy
import shlex
import signal
import struct
import subprocess
import sys
import time
import tty
import venv

import pytest
import rclpy
from launch import LaunchContext
from launch.utilities import perform_substitutions
from launch_ros.actions import Node as LaunchNode
from auto_aim_interfaces.msg import AimCommand, Armor, Armors, Target
from rclpy.duration import Duration
from rclpy.parameter import Parameter
from experiment_parameters import ParameterClient
from rclpy.qos import qos_profile_sensor_data
import yaml

from experiment_motion import MotionDifference

REPOSITORY = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPOSITORY / 'rm_serial_driver/scripts'))
sys.path.insert(0, str(REPOSITORY / 'rm_aimer/scripts'))
from protocol import crc16
from basic_aimer_node import BasicAimerNode


def test_detector_interpreter_preserves_virtualenv_imports(tmp_path):
    environment = tmp_path / 'detector env'
    venv.EnvBuilder(symlinks=True, with_pip=False).create(environment)
    interpreter = environment / 'bin/python'
    # This module exists only in the venv, like the real detector's ultralytics dependency.
    site_packages = environment / f'lib/python{sys.version_info.major}.{sys.version_info.minor}/site-packages'
    (site_packages / 'experiment_venv_marker.py').write_text('VALUE = "virtualenv dependency"\n')
    config = yaml.safe_load((REPOSITORY / 'auto_aim_bringup/params/experiment.yaml').read_text())
    config['experiment']['ros__parameters']['start_detector'] = True
    config['experiment']['ros__parameters']['detector_python'] = os.path.relpath(interpreter, REPOSITORY)
    path = tmp_path / 'experiment.yaml'
    path.write_text(yaml.safe_dump(config))
    context = LaunchContext()
    context.launch_configurations.update(project_root=str(REPOSITORY), config=str(path), serial_only='false')
    launch = runpy.run_path(str(REPOSITORY / 'auto_aim_bringup/launch/experiment_test.launch.py'))
    actions = launch['_start'](context)
    detector = next(action for action in actions
                    if isinstance(action, LaunchNode) and action.node_package == 'yolo_armor_detector')
    prefix = perform_substitutions(context, detector.process_description.prefix)
    result = subprocess.run(shlex.split(prefix) + [
        '-c', 'import sys, experiment_venv_marker as marker; print(sys.prefix); print(marker.VALUE)'],
        capture_output=True, text=True, timeout=5)
    assert result.returncode == 0, result.stderr
    assert result.stdout.splitlines() == [str(environment), 'virtualenv dependency']


def test_critical_startup_failure_returns_nonzero_and_chinese_reason(tmp_path):
    config = yaml.safe_load((REPOSITORY / 'auto_aim_bringup/params/experiment.yaml').read_text())
    config['experiment']['ros__parameters'].update(start_rviz=False, start_plotjuggler=False)
    config['serial_bridge']['ros__parameters'].update(
        port=str(tmp_path / 'missing_serial_port'), transport='invalid_transport')
    path = tmp_path / 'experiment.yaml'
    path.write_text(yaml.safe_dump(config))
    env = dict(os.environ, RMW_IMPLEMENTATION='rmw_fastrtps_cpp', ROS_LOCALHOST_ONLY='1',
               CYCLONEDDS_URI=f'file://{REPOSITORY}/auto_aim_bringup/params/experiment_cyclonedds.xml')
    process = subprocess.Popen([
        'ros2', 'launch', 'auto_aim_bringup', 'experiment_test.launch.py',
        f'project_root:={REPOSITORY}', f'config:={path}', 'serial_only:=true'],
        env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, start_new_session=True)
    try:
        output, _ = process.communicate(timeout=15)
        assert process.returncode != 0, output
        assert '实验节点 serial_bridge 已退出，退出码 1' in output
        assert 'transport must be serial, windows, or windows_duplex' in output
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.communicate(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.communicate()


def test_telemetry_distinguishes_waiting_for_target_from_real_failure():
    from types import SimpleNamespace
    from std_msgs.msg import String
    from experiment_telemetry import ExperimentTelemetry

    rclpy.init()
    node = ExperimentTelemetry()
    messages = []
    publisher = node.status_pub
    node.status_pub = SimpleNamespace(publish=messages.append)
    try:
        node.connected = node.alive = True
        node.solution_status(String(data='{"reason":"not_tracking"}'))
        node.health()
        assert '等待识别到可用装甲板' in messages[-1].data
        assert '失败' not in messages[-1].data
        assert '无效' not in messages[-1].data
        node.solution_status(String(data='{"reason":"target_timeout"}'))
        node.health()
        assert '目标数据超时' in messages[-1].data
        node.solution_status(String(data='{"reason":"ballistic target unreachable"}'))
        node.health()
        assert '瞄准解算失败：ballistic target unreachable' in messages[-1].data
    finally:
        node.status_pub = publisher
        node.destroy_node()
        rclpy.shutdown()


def target_at(seconds, velocity, target_id='1', tracking=True):
    message = Target()
    message.header.stamp.sec = int(seconds)
    message.header.stamp.nanosec = round((seconds % 1) * 1e9)
    message.header.frame_id = 'odom'
    message.tracking, message.id = tracking, target_id
    message.velocity.x, message.velocity.y, message.velocity.z = velocity[:3]
    message.v_yaw = velocity[3]
    return message


def test_acceleration_uses_source_time_and_resets_on_target_change():
    difference = MotionDifference()
    assert difference.update(target_at(10, (0., 1., 2., 0.))) is None
    assert difference.update(target_at(10.25, (1., 2., 1., 0.5))) == pytest.approx((4, 4, -4, 2))
    assert difference.update(target_at(10.5, (90., 90., 90., 90.), target_id='2')) is None
    assert difference.update(target_at(10.5, (91., 91., 91., 91.), target_id='2')) is None
    assert difference.update(target_at(11, (0., 0., 0., 0.), tracking=False)) is None
    assert difference.update(target_at(12, (10., 10., 10., 10.))) is None


def test_live_prediction_changes_the_next_solution():
    rclpy.init()
    node = BasicAimerNode(parameter_overrides=[Parameter('aim_frame', value='odom')])
    outputs = []
    original = node.publisher
    from types import SimpleNamespace
    node.publisher = SimpleNamespace(publish=outputs.append)
    try:
        target = target_at(10, (0., 1., 0., 0.))
        target.armors_num = 4
        target.position.x = 5.0
        target.radius_1, target.radius_2 = 0.2, 0.3
        node.target_callback(target)
        assert outputs[-1].valid and outputs[-1].yaw == 0
        result = node.set_parameters_atomically([Parameter('prediction_time', value=0.2)])
        assert result.successful
        node.target_callback(target)
        assert outputs[-1].valid
        assert outputs[-1].yaw == pytest.approx(math.atan2(0.2, 4.8))
        assert not node.set_parameters_atomically([Parameter('prediction_time', value=-0.1)]).successful
        assert node.get_parameter('prediction_time').value == 0.2
    finally:
        node.publisher = original
        node.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize('serial_only', [False, True])
def test_direct_launch_with_pty_feedback_angles_and_tuning(tmp_path, serial_only):
    master, slave = pty.openpty()
    tty.setraw(slave)  # A serial device does not echo bytes before the driver opens it.
    os.set_blocking(master, False)
    config = yaml.safe_load((REPOSITORY / 'auto_aim_bringup/params/experiment.yaml').read_text())
    config['experiment']['ros__parameters'].update(
        start_camera=False, start_detector=False, start_rviz=False, start_plotjuggler=False,
        start_tracker=True, start_aimer=True, start_motion=True)
    config['serial_bridge']['ros__parameters']['port'] = os.ttyname(slave)
    path = tmp_path / 'experiment.yaml'
    path.write_text(yaml.safe_dump(config))
    env = dict(os.environ, RMW_IMPLEMENTATION='rmw_fastrtps_cpp', ROS_LOCALHOST_ONLY='1',
               CYCLONEDDS_URI=f'file://{REPOSITORY}/auto_aim_bringup/params/experiment_cyclonedds.xml')
    log_path = tmp_path / 'pipeline.log'
    with log_path.open('w') as log:
        process = subprocess.Popen([
            'ros2', 'launch', 'auto_aim_bringup', 'experiment_test.launch.py',
            f'project_root:={REPOSITORY}', f'config:={path}',
            f'serial_only:={str(serial_only).lower()}'], env=env, stdout=log,
            stderr=subprocess.STDOUT, start_new_session=True)
    # Both probe and subprocess use the same transport.
    os.environ.update({k: env[k] for k in ('RMW_IMPLEMENTATION', 'ROS_LOCALHOST_ONLY', 'CYCLONEDDS_URI')})
    rclpy.init()
    node = rclpy.create_node('experiment_pty_probe')
    channels = {name: [] for name in ('feedback', 'target', 'raw', 'unpredicted', 'solved', 'wire_target')}
    for name, values in channels.items():
        node.create_subscription(AimCommand, f'/experiment/angles/{name}', values.append, qos_profile_sensor_data)
    tracked = []
    node.create_subscription(Target, '/tracker/target', tracked.append, qos_profile_sensor_data)
    publisher = node.create_publisher(Armors, '/detector/armors', qos_profile_sensor_data)
    client = ParameterClient(node, '/armor_tracker')
    wire = bytearray()
    sequence = 0

    def pump(duration, publish=True):
        nonlocal sequence
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            cycle_end = time.monotonic() + 0.02
            sequence += 1
            body = b'\xb5' + struct.pack('<II6fB', sequence, sequence*10, 1., 0., 0., 0., 0.2, 0., 4)
            os.write(master, body + struct.pack('<H', crc16(body)) + b'\x5b\x5a')
            if publish:
                armors = Armors()
                armors.header.stamp = (node.get_clock().now() - Duration(seconds=0.03)).to_msg()
                armors.header.frame_id = 'odom'
                armor = Armor(number='1', type='small', distance_to_image_center=0.)
                armor.pose.position.x, armor.pose.position.z = 3., 0.2
                armor.pose.orientation.w = 1.
                armors.armors = [armor]
                publisher.publish(armors)
            while time.monotonic() < cycle_end:
                rclpy.spin_once(node, timeout_sec=0.002)
            try:
                wire.extend(os.read(master, 4096))
            except BlockingIOError:
                pass
            assert process.poll() is None, log_path.read_text()

    try:
        deadline = time.monotonic() + 15
        expected = ('feedback',) if serial_only else tuple(channels)
        while not all(channels[name] for name in expected) and time.monotonic() < deadline:
            pump(0.1)
        assert all(channels[name] for name in expected), {k: len(v) for k, v in channels.items()} | {'log': log_path.read_text()}
        if serial_only:
            pump(0.2)
            assert not wire
            assert not channels['target']
            return
        # Absolute controller target and feedback have the same native angle convention.
        assert channels['feedback'][-1].yaw == pytest.approx(0.2, abs=1e-6)
        assert channels['target'][-1].header.frame_id == 'controller_joint_targets_preview'
        starts = [i for i in range(len(wire)-10) if wire[i] == 0xA5 and wire[i+9:i+11] == b'\x5a\x5b']
        assert starts
        packed = struct.unpack_from('<ff', wire, starts[-1]+1)
        observed = channels['wire_target'][-1]
        assert packed == pytest.approx((observed.yaw, observed.pitch), abs=1e-5)
        active = [target for target in tracked if target.tracking]
        assert active and all(target.armors_num == 4 for target in active)
        assert active[-1].radius_1 == pytest.approx(0.2, abs=1e-5)
        assert active[-1].radius_2 == pytest.approx(0.2, abs=1e-5)
        assert active[-1].position.x - active[-1].radius_1 == pytest.approx(3.0, abs=1e-5)
        assert client.services_are_ready()
        future = client.get_parameters([
            'ekf.r_xyz_min', 'ekf.sigma2_q_xyz_max', 'ekf.r_yaw', 'ekf.sigma2_q_yaw_max'])
        while not future.done():
            pump(0.02)
        assert [v.double_value for v in future.result().values] == pytest.approx(
            [4e-4, 0.05, 0.005, 8.0])
        aimer_client = ParameterClient(node, '/aimer')
        assert aimer_client.services_are_ready()
        future = aimer_client.set_parameters_atomically([Parameter('prediction_time', value=0.02)])
        while not future.done():
            pump(0.02)
        assert future.result().result.successful
        future = aimer_client.set_parameters_atomically([Parameter('prediction_time', value=-0.1)])
        while not future.done():
            pump(0.02)
        assert not future.result().result.successful
        # Missing observations stop TX after the existing runtime freshness timeouts.
        pump(0.6, publish=False)
        wire.clear()
        pump(0.2, publish=False)
        assert not wire
    finally:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()
        node.destroy_node()
        rclpy.shutdown()
        os.close(master)
        os.close(slave)


def test_console_stop_forwards_sigint_with_terminal_stdin(tmp_path, monkeypatch):
    from queue import Queue
    from types import SimpleNamespace
    from experiment_console import ExperimentConsole

    master, slave = pty.openpty()
    terminal_master, terminal_slave = pty.openpty()
    tty.setraw(slave)
    config = yaml.safe_load((REPOSITORY / 'auto_aim_bringup/params/experiment.yaml').read_text())
    config['experiment']['ros__parameters'].update(start_rviz=False, start_plotjuggler=False)
    config['serial_bridge']['ros__parameters']['port'] = os.ttyname(slave)
    path = tmp_path / 'experiment.yaml'
    path.write_text(yaml.safe_dump(config))
    env = dict(os.environ, RMW_IMPLEMENTATION='rmw_fastrtps_cpp', ROS_LOCALHOST_ONLY='1',
               CYCLONEDDS_URI=f'file://{REPOSITORY}/auto_aim_bringup/params/experiment_cyclonedds.xml')
    popen = subprocess.Popen

    def launch_with_terminal(args, **kwargs):
        return popen(args, stdin=terminal_slave, env=env, **kwargs)

    monkeypatch.setattr(subprocess, 'Popen', launch_with_terminal)
    # Exercise the real panel methods with only the Tk controls replaced.
    console = ExperimentConsole.__new__(ExperimentConsole)
    console.project, console.path = REPOSITORY, path
    console.process = None
    console.lines = Queue()
    console.save = lambda: True
    console.append = lambda message: None
    console.status = SimpleNamespace(set=lambda message: None)
    console.switches = {'start_plotjuggler': SimpleNamespace(get=lambda: False)}
    output = []

    def drain():
        while not console.lines.empty():
            output.append(console.lines.get_nowait())
        return ''.join(output)

    try:
        console.start(serial_only=True)
        deadline = time.monotonic() + 10
        while 'Publishing odom ->' not in drain() and time.monotonic() < deadline:
            assert console.process.poll() is None, drain()
            time.sleep(0.02)
        assert 'Publishing odom ->' in drain(), drain()
        console.stop()
        console.process.wait(timeout=8)
        deadline = time.monotonic() + 2
        while 'process has finished cleanly' not in drain() and time.monotonic() < deadline:
            time.sleep(0.01)
        log = drain()
        assert console.process.returncode == 0, log
        assert "sending signal 'SIGINT'" in log
        assert 'SIGTERM' not in log
        assert 'Traceback' not in log
    finally:
        if console.process is not None and console.process.poll() is None:
            os.killpg(console.process.pid, signal.SIGKILL)
            console.process.wait()
        for descriptor in (master, slave, terminal_master, terminal_slave):
            os.close(descriptor)


@pytest.mark.parametrize('signum', [signal.SIGINT, signal.SIGTERM])
def test_console_signal_closes_tk_after_ros_cleanup(tmp_path, signum):
    ready = tmp_path / 'console_ready'
    probe = tmp_path / 'console_signal_probe.py'
    probe.write_text("""
from pathlib import Path
from queue import Queue
import sys
import tkinter as tk
import rclpy
from rclpy.node import Node
import experiment_console as console

interpreter = tk.Tcl()

class Window:
    def __init__(self):
        self.interp = interpreter
    def after(self, *args):
        return self.interp.after(*args)
    def mainloop(self):
        self.interp.eval('vwait finished')
    def destroy(self):
        self.interp.setvar('finished', 1)

class Probe(console.ExperimentConsole):
    def __init__(self, window, project, config):
        self.window = window
        self.node = Node('console_signal_probe')
        self.process = None
        self.closing = False
        self.lines = Queue()
        self.pending = []
        self.window.after(10, self.tick)
        ready.touch()

ready = Path(sys.argv[1])
console.tk.Tk = Window
console.ExperimentConsole = Probe
sys.argv = [sys.argv[0]]
console.main()
assert not rclpy.ok(), 'ROS context was not cleaned up'
print('panel closed after ROS cleanup', flush=True)
""")
    env = dict(os.environ)
    env['PYTHONPATH'] = str(REPOSITORY / 'auto_aim_bringup/scripts') + os.pathsep + env.get('PYTHONPATH', '')
    process = subprocess.Popen([sys.executable, str(probe), str(ready)], env=env,
                               stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    try:
        deadline = time.monotonic() + 10
        while not ready.exists() and process.poll() is None and time.monotonic() < deadline:
            time.sleep(0.01)
        assert ready.exists(), 'console did not initialize'
        time.sleep(0.1)
        process.send_signal(signum)
        output, _ = process.communicate(timeout=5)
        assert process.returncode == 0, output
        assert 'panel closed after ROS cleanup' in output
        assert 'Traceback' not in output
    finally:
        if process.poll() is None:
            process.kill()
            process.communicate()


@pytest.mark.parametrize('interrupt', [False, True])
def test_viewer_preserves_failure_and_accepts_requested_interrupt(tmp_path, interrupt):
    ready = tmp_path / 'viewer_ready'
    driver = tmp_path / 'viewer_driver.py'
    driver.write_text('import sys\nfrom experiment_plotjuggler import run\nsys.exit(run(sys.argv[1:]))\n')
    command = ['/bin/sh', '-c', 'touch "$1"; exec /bin/sleep 30', 'viewer', str(ready)] if interrupt else ['/bin/sh', '-c', 'exit 7']
    process = subprocess.Popen([sys.executable, str(driver), *command], env=os.environ.copy(),
                               stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    try:
        if interrupt:
            deadline = time.monotonic() + 5
            while not ready.exists() and process.poll() is None and time.monotonic() < deadline:
                time.sleep(0.01)
            assert ready.exists(), 'viewer did not start'
            process.send_signal(signal.SIGINT)
        output, _ = process.communicate(timeout=5)
        assert process.returncode == (0 if interrupt else 7), output
        assert 'Traceback' not in output
    finally:
        if process.poll() is None:
            process.kill()
            process.communicate()


def test_console_save_persists_rotating_model_and_ekf_parameters(tmp_path):
    from types import SimpleNamespace
    import experiment_console as console_mod

    source = REPOSITORY / 'auto_aim_bringup/params/experiment.yaml'
    path = tmp_path / 'experiment.yaml'
    path.write_text(source.read_text(encoding='utf-8'), encoding='utf-8')
    panel = console_mod.ExperimentConsole.__new__(console_mod.ExperimentConsole)
    panel.path = path
    panel.config = yaml.safe_load(path.read_text(encoding='utf-8'))
    assert console_mod.get_value(panel.config, 'armor_tracker', 'tracker.motion_model') == 'rotating'
    panel.port = SimpleNamespace(get=lambda: '/dev/ttyACM0')
    panel.baud = SimpleNamespace(get=lambda: '115200')
    panel.rx_only = SimpleNamespace(get=lambda: False)
    panel.motion_model = SimpleNamespace(get=lambda: 'rotating')
    panel.switches = {
        key: SimpleNamespace(get=lambda v=console_mod.get_value(panel.config, 'experiment', key): v)
        for key, _ in console_mod.SWITCHES
    }
    values = {
        (node, key): str(console_mod.get_value(panel.config, node, key))
        for node, key, _ in console_mod.TUNING
    }
    values['armor_tracker', 'ekf.sigma2_q_yaw_max'] = '12.0'
    values['armor_tracker', 'ekf.sigma2_q_r'] = '60.0'
    values['armor_tracker', 'ekf.r_yaw'] = '0.0001'
    panel.entries = {
        key: SimpleNamespace(get=lambda k=key: values[k]) for key in values
    }
    logs = []
    panel.append = logs.append
    assert panel.save() is True
    saved = yaml.safe_load(path.read_text(encoding='utf-8'))
    assert console_mod.get_value(saved, 'armor_tracker', 'tracker.motion_model') == 'rotating'
    assert console_mod.get_value(saved, 'armor_tracker', 'ekf.sigma2_q_yaw_max') == pytest.approx(12.0)
    assert console_mod.get_value(saved, 'armor_tracker', 'ekf.sigma2_q_r') == pytest.approx(60.0)
    assert console_mod.get_value(saved, 'armor_tracker', 'ekf.r_yaw') == pytest.approx(1e-4)

    values['armor_tracker', 'ekf.sigma2_q_yaw_max'] = '2.0'
    assert panel.save() is False
    assert any('ekf.sigma2_q_yaw_max 必须 >= ekf.sigma2_q_yaw_min' in msg for msg in logs)

