import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from types import SimpleNamespace

import pytest
import rclpy
from auto_aim_interfaces.msg import AimCommand, Target
from geometry_msgs.msg import TransformStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data

from basic_aimer_node import BasicAimerNode
from aimer_geometry import Point3, solve_ballistic_pitch

os.environ.setdefault("ROS_DOMAIN_ID", "90")


def test_node_publishes_geometry_invalid_target_and_timeout():
    rclpy.init()
    aimer = BasicAimerNode(
        parameter_overrides=[
            Parameter("target_timeout", value=0.1),
            Parameter("check_period", value=0.01),
            Parameter("aim_frame", value="gimbal_link"),
        ]
    )
    probe = rclpy.create_node("aimer_test_probe")
    commands = []
    probe.create_subscription(
        AimCommand, "/aimer/aim_command", commands.append, qos_profile_sensor_data
    )
    publisher = probe.create_publisher(Target, "/tracker/target", qos_profile_sensor_data)
    executor = SingleThreadedExecutor()
    executor.add_node(aimer)
    executor.add_node(probe)

    def spin_for(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.01)

    try:
        spin_for(0.5)
        target = Target()
        target.header.stamp = probe.get_clock().now().to_msg()
        target.header.frame_id = "gimbal_link"
        target.tracking = True
        target.armors_num = 4
        target.position.x = 5.0
        target.position.z = 0.5
        target.radius_1 = 0.2
        target.radius_2 = 0.3
        for _ in range(3):
            publisher.publish(target)
            spin_for(0.03)
        valid = [command for command in commands if command.valid]
        assert valid
        assert valid[-1].yaw == 0.0
        assert valid[-1].pitch == pytest.approx(math.atan2(0.5, 4.8))
        assert valid[-1].header.stamp == target.header.stamp

        spin_for(0.15)
        assert commands[-1].valid is False

        target.tracking = False
        publisher.publish(target)
        spin_for(0.05)
        assert commands[-1].valid is False
    finally:
        executor.remove_node(probe)
        executor.remove_node(aimer)
        probe.destroy_node()
        aimer.destroy_node()
        executor.shutdown()
        rclpy.shutdown()


def test_cross_frame_target_uses_registered_point_transform():
    rclpy.init()
    aimer = BasicAimerNode(parameter_overrides=[Parameter('aim_frame', value='pitch_joint')])
    commands = []
    original_publisher = aimer.publisher
    aimer.publisher = SimpleNamespace(publish=commands.append)
    try:
        transform = TransformStamped()
        transform.header.frame_id = 'pitch_joint'
        transform.child_frame_id = 'odom'
        transform.transform.translation.y = 1.0
        transform.transform.translation.z = 0.5
        transform.transform.rotation.w = 1.0
        aimer.tf_buffer.set_transform_static(transform, 'test')
        target = Target()
        target.header.frame_id = 'odom'
        target.header.stamp = aimer.get_clock().now().to_msg()
        target.tracking = True
        target.armors_num = 4
        target.position.x = 5.0
        target.radius_1 = 0.2
        target.radius_2 = 0.3
        aimer.target_callback(target)
        assert commands[-1].valid
        assert commands[-1].header.stamp == target.header.stamp
        assert commands[-1].yaw == pytest.approx(math.atan2(1.0, 4.8))
        assert commands[-1].pitch == pytest.approx(math.atan2(0.5, math.hypot(4.8, 1.0)))
        target.header.frame_id = 'missing_frame'
        aimer.target_callback(target)
        assert not commands[-1].valid
    finally:
        aimer.publisher = original_publisher
        aimer.destroy_node()
        rclpy.shutdown()


def test_ballistic_mode_publishes_compensated_pitch_and_rejects_unreachable_target():
    rclpy.init()
    aimer = BasicAimerNode(parameter_overrides=[
        Parameter('aim_frame', value='muzzle'),
        Parameter('ballistics_enabled', value=True),
        Parameter('projectile_speed', value=20.0),
        Parameter('muzzle_frame', value='muzzle'),
        Parameter('gravity_frame', value='muzzle'),
    ])
    commands = []
    original_publisher = aimer.publisher
    aimer.publisher = SimpleNamespace(publish=commands.append)
    try:
        target = Target()
        target.header.frame_id = 'muzzle'
        target.tracking = True
        target.armors_num = 4
        target.position.x = 5.0
        target.position.z = 0.5
        target.radius_1 = 0.2
        target.radius_2 = 0.3
        aimer.target_callback(target)
        assert commands[-1].valid
        assert commands[-1].pitch > math.atan2(0.5, 4.8)

        target.velocity.y = 1.0
        aimer.target_callback(target)
        assert commands[-1].valid
        moving_yaw = commands[-1].yaw
        moving_pitch = commands[-1].pitch
        assert moving_yaw > 0.0
        assert moving_pitch > 0.0
        flight_time = math.hypot(4.8, math.tan(moving_yaw) * 4.8) / (
            20.0 * math.cos(moving_pitch)
        )
        assert moving_yaw == pytest.approx(math.atan2(flight_time, 4.8), abs=0.001)

        target.velocity.y = 0.0
        target.v_yaw = 1.0
        aimer.target_callback(target)
        assert commands[-1].valid
        assert commands[-1].yaw < 0.0

        target.position.x = 100.0
        aimer.target_callback(target)
        assert not commands[-1].valid
    finally:
        aimer.publisher = original_publisher
        aimer.destroy_node()
        rclpy.shutdown()


def test_ballistics_uses_offset_muzzle_and_returns_angles_in_pitched_frame():
    rclpy.init()
    aimer = BasicAimerNode(parameter_overrides=[
        Parameter('aim_frame', value='pitch_joint'),
        Parameter('ballistics_enabled', value=True),
        Parameter('projectile_speed', value=20.0),
        Parameter('muzzle_frame', value='muzzle'),
        Parameter('gravity_frame', value='odom'),
    ])
    commands = []
    original_publisher = aimer.publisher
    aimer.publisher = SimpleNamespace(publish=commands.append)
    try:
        pitch = 0.3
        joint = TransformStamped()
        joint.header.frame_id = 'odom'
        joint.child_frame_id = 'pitch_joint'
        joint.transform.rotation.y = -math.sin(pitch / 2.0)
        joint.transform.rotation.w = math.cos(pitch / 2.0)
        aimer.tf_buffer.set_transform_static(joint, 'test')

        muzzle = TransformStamped()
        muzzle.header.frame_id = 'pitch_joint'
        muzzle.child_frame_id = 'muzzle'
        muzzle.transform.translation.x = 0.2
        muzzle.transform.rotation.w = 1.0
        aimer.tf_buffer.set_transform_static(muzzle, 'test')

        target = Target()
        target.header.frame_id = 'odom'
        target.tracking = True
        target.armors_num = 4
        target.position.x = 5.0
        target.position.z = 0.5
        target.radius_1 = 0.2
        target.radius_2 = 0.3
        aimer.target_callback(target)
        assert commands[-1].valid
        world_point = Point3(4.8 - 0.2 * math.cos(pitch), 0.0,
                             0.5 - 0.2 * math.sin(pitch))
        world_pitch, _ = solve_ballistic_pitch(world_point, 20.0)
        assert commands[-1].yaw == pytest.approx(0.0)
        assert commands[-1].pitch == pytest.approx(world_pitch - pitch)
    finally:
        aimer.publisher = original_publisher
        aimer.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize('active_callback', [False, True])
def test_sigint_finishes_worker_before_context_shutdown(tmp_path, active_callback):
    ready = tmp_path / 'aimer_ready'
    script = tmp_path / 'aimer_shutdown_probe.py'
    script.write_text("""
from pathlib import Path
import sys
import time
from rclpy.node import Node
from std_msgs.msg import String
import basic_aimer_node as aimer

class Probe(Node):
    def __init__(self):
        super().__init__('aimer_shutdown_probe')
        self.publisher = self.create_publisher(String, '/shutdown_probe', 1)
        if sys.argv[2] == 'True':
            self.timer = self.create_timer(0.01, self.callback)
        else:
            Path(sys.argv[1]).touch()

    def callback(self):
        self.timer.cancel()
        # Queue more work than the two workers can run at once.
        for _ in range(3):
            self.executor.create_task(self.delayed_publish)
        Path(sys.argv[1]).touch()
        time.sleep(0.25)

    def delayed_publish(self):
        time.sleep(0.25)
        self.publisher.publish(String(data='callback finished'))
        print('worker published with valid context', flush=True)

    def destroy_node(self):
        assert self.context.ok(), 'ROS context was shut down before worker cleanup'
        print('node cleanup with valid context', flush=True)
        return super().destroy_node()

aimer.BasicAimerNode = Probe
aimer.main()
""")
    process = subprocess.Popen([sys.executable, str(script), str(ready), str(active_callback)],
                               env=os.environ.copy(), stdout=subprocess.PIPE,
                               stderr=subprocess.STDOUT, text=True)
    try:
        deadline = time.monotonic() + 10
        while not ready.exists() and process.poll() is None and time.monotonic() < deadline:
            time.sleep(0.01)
        assert ready.exists(), 'aimer probe did not start'
        process.send_signal(signal.SIGINT)
        output, _ = process.communicate(timeout=5)
        assert process.returncode == 0, output
        assert 'node cleanup with valid context' in output
        if active_callback:
            assert output.count('worker published with valid context') == 3, output
        assert 'Traceback' not in output
        assert 'exception was never retrieved' not in output
    finally:
        if process.poll() is None:
            process.kill()
            process.communicate()


def test_hysteresis_selector_prevents_boundary_chatter_and_survives_armor_jump():
    from aimer_geometry import RotatingPlateSelector

    selector = RotatingPlateSelector(anti_spin_enabled=False)
    center = Point3(2.0, 0.0, 0.1)
    zero_v = Point3(0.0, 0.0, 0.0)
    origin = Point3(0.0, 0.0, 0.0)

    # Lock onto plate 0 near +30 deg, then jitter +/-2 deg around the handoff boundary.
    yaws = [math.radians(28.0), math.radians(34.0), math.radians(32.5), math.radians(35.0)]
    selected_yaws = []
    for idx, yaw in enumerate(yaws):
        t = 10.0 + idx * 0.01
        _, aim_pt, _, sel_yaw, _ = selector.select(
            center, zero_v, yaw, 2.0, 4, 0.26, 0.26, 0.0, 0.0, origin, "armor", "odom", t
        )
        selector.commit("armor", "odom", t, sel_yaw)
        selected_yaws.append(sel_yaw)
        # Front-window clamp bounds lateral excursion to +/-32 deg on the 0.26 m circle.
        assert abs(aim_pt.y) <= 0.26 * math.sin(math.radians(32.0)) + 1e-9

    # No back-and-forth chatter between adjacent plates across the jittery frames.
    assert all(abs(b - a) < 0.2 for a, b in zip(selected_yaws, selected_yaws[1:]))

    # Simulate tracker handleArmorJump shifting target.yaw by -90 deg while tracking continues.
    _, aim_before, _, yaw_before, _ = selector.select(
        center, zero_v, math.radians(10.0), 2.0, 4, 0.26, 0.26, 0.0, 0.0, origin, "armor", "odom", 11.0
    )
    selector.commit("armor", "odom", 11.0, yaw_before)
    _, aim_after, _, _, _ = selector.select(
        center,
        zero_v,
        math.radians(10.0) - math.pi / 2.0 + 2.0 * 0.01,
        2.0,
        4,
        0.26,
        0.26,
        0.0,
        0.0,
        origin,
        "armor",
        "odom",
        11.01,
    )
    assert abs(aim_after.y - aim_before.y) < 0.01


def test_center_lock_anti_spin_eliminates_yaw_swing_and_supports_narrow_window():
    rclpy.init()
    aimer = BasicAimerNode(
        parameter_overrides=[
            Parameter("aim_frame", value="odom"),
            Parameter("anti_spin_v_yaw_thres", value=1.2),
            Parameter("anti_spin_max_track_angle_deg", value=0.0),
        ]
    )
    commands = []
    original_publisher = aimer.publisher
    aimer.publisher = SimpleNamespace(publish=commands.append)
    try:
        for idx, yaw_deg in enumerate((-35.0, -15.0, 0.0, 20.0, 40.0)):
            target = Target()
            target.header.frame_id = "odom"
            target.header.stamp.sec = 20
            target.header.stamp.nanosec = idx * 10_000_000
            target.tracking = True
            target.id = "armor"
            target.armors_num = 4
            target.position.x = 2.0
            target.position.z = 0.3
            target.yaw = math.radians(yaw_deg)
            target.v_yaw = 2.5
            target.radius_1 = 0.25
            target.radius_2 = 0.25
            aimer.target_callback(target)
            assert commands[-1].valid
            assert commands[-1].yaw == pytest.approx(0.0, abs=1e-9)
            assert commands[-1].pitch == pytest.approx(math.atan2(0.3, 2.0 - 0.25), abs=1e-9)

        # Live narrow-window tuning (3.0 deg) bounds horizontal excursion to +/-3.0 deg.
        assert aimer.set_parameters_atomically(
            [Parameter("anti_spin_max_track_angle_deg", value=3.0)]
        ).successful
        target.header.stamp.nanosec = 90_000_000
        target.yaw = math.radians(35.0)
        aimer.target_callback(target)
        assert commands[-1].valid
        assert abs(commands[-1].yaw) == pytest.approx(math.radians(3.0), abs=1e-6)
    finally:
        aimer.publisher = original_publisher
        aimer.destroy_node()
        rclpy.shutdown()

