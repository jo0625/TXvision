"""Run the permission publisher and bridge on a PTY; verify A5 aim and A6 permission bytes."""
import json
import os
from pathlib import Path
import pty
import signal
import struct
import subprocess
import sys
import time

os.environ.update(ROS_DOMAIN_ID="215", ROS_LOCALHOST_ONLY="1", RMW_IMPLEMENTATION="rmw_fastrtps_cpp")
import rclpy
from auto_aim_interfaces.msg import AimCommand
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from protocol import crc16

ROOT = Path(__file__).resolve().parents[2]
A5 = struct.pack("<BffBB", 0xA5, .25, -.125, 0x5A, 0x5B)


def parse_frames(wire):
    """Split the bridge's interleaved A5 (11B) and A6 (8B) output."""
    frames = []
    i = 0
    while i < len(wire):
        if wire[i] == 0xA5 and i + 11 <= len(wire):
            frames.append(("aim", wire[i:i + 11]))
            i += 11
        elif wire[i] == 0xA6 and i + 8 <= len(wire):
            frames.append(("permission", wire[i:i + 8]))
            i += 8
        else:
            i += 1
    return frames


def test_permission_frame_is_independent_of_aim_transmission(tmp_path):
    master, slave = pty.openpty()
    os.set_blocking(master, False)
    processes = []
    logs = []

    def start(script, args):
        log = (tmp_path / (script.stem + ".log")).open("w")
        logs.append(log)
        p = subprocess.Popen([sys.executable, str(script), "--ros-args", *args],
                             stdout=log, stderr=subprocess.STDOUT, env=os.environ.copy())
        processes.append(p)
        return p

    bridge = start(ROOT / "rm_serial_driver/scripts/serial_bridge_node.py", [
        "-p", f"port:={os.ttyname(slave)}", "-p", "require_fire_permission:=true",
        "-p", "fire_permission_timeout:=0.1", "-p", "command_rate:=100.0",
        "-p", "publish_diagnostics:=true"])
    producer = start(ROOT / "rm_fire_control/scripts/fire_permission_node.py", [
        "-r", "__node:=fire_permission_control", "-p", "enabled:=true",
        "-p", "calibration_verified:=true", "-p", "preview_only:=false",
        "-p", "command_topic:=/fire_test/command", "-p", "decision_topic:=/fire_control/decision"])
    rclpy.init()
    node = rclpy.create_node("fire_gate_pty_probe")
    aim_publisher = node.create_publisher(
        AimCommand, "/serial_bridge/aim_command", qos_profile_sensor_data)
    permission_command = node.create_publisher(
        AimCommand, "/fire_test/command", qos_profile_sensor_data)
    decisions = []
    tx_events = []
    node.create_subscription(String, "/serial_bridge/tx_event",
                             lambda m: tx_events.append(json.loads(m.data)),
                             qos_profile_sensor_data)
    node.create_subscription(String, "/fire_control/decision",
                             lambda m: decisions.append(json.loads(m.data)), 100)
    seq = 0
    wire = bytearray()

    def pump(duration, valid=True, mode=6, send=True):
        nonlocal seq
        end = time.monotonic() + duration
        while time.monotonic() < end:
            seq += 1
            body = b"\xb5" + struct.pack("<II6fB", seq, seq * 10, 1., 0., 0., 0., .25, -.125, mode)
            os.write(master, body + struct.pack("<H", crc16(body)) + b"\x5b\x5a")
            if send:
                message = AimCommand(valid=valid, yaw=.25, pitch=-.125)
                message.header.stamp = node.get_clock().now().to_msg()
                message.header.frame_id = "controller_joint_targets_preview"
                aim_publisher.publish(message)
                permission_command.publish(message)
            until = time.monotonic() + .01
            while time.monotonic() < until:
                rclpy.spin_once(node, timeout_sec=.001)
            try:
                wire.extend(os.read(master, 65536))
            except BlockingIOError:
                pass

    try:
        pump(1.0, send=False)
        assert bridge.poll() is None and producer.poll() is None
        # The bridge must now accept ordinary aim commands even while permission is enforced.
        assert aim_publisher.get_subscription_count() >= 1
        wire.clear()
        pump(.2, send=False)
        assert bytes(wire) == b""

        wire.clear()
        pump(.6)
        frames = parse_frames(bytes(wire))
        aim_frames = [data for kind, data in frames if kind == "aim"]
        permission_frames = [data for kind, data in frames if kind == "permission"]
        assert aim_frames and all(frame == A5 for frame in aim_frames)
        assert permission_frames
        assert all(frame[1] in (0, 1)
                   and frame[-2:] == b"\x5a\x5b"
                   and struct.unpack_from("<H", frame, 4)[0] == crc16(frame[1:4])
                   for frame in permission_frames)
        assert permission_frames[-1][1] == 1
        assert decisions[-1]["allowed"] and decisions[-1]["preview_only"] is False
        events = [e for e in tx_events if e["event"] == "host_write_returned"]
        assert events
        assert events[-1]["fire_permission"] is True
        assert events[-1]["wire_hex"] == A5.hex()
        assert events[-1]["permission_wire_hex"].startswith("a601")
        assert events[-1]["bytes_written"] == 19

        # Denied permission keeps the aim angle flowing with allow=0 in the A6 frame.
        producer.send_signal(signal.SIGINT)
        producer.wait(timeout=5)
        pump(.3)
        wire.clear()
        pump(.3)
        frames = parse_frames(bytes(wire))
        aim_frames = [data for kind, data in frames if kind == "aim"]
        permission_frames = [data for kind, data in frames if kind == "permission"]
        # With no permission source the bridge still aims but advertises allow=0.
        # If the command gate expired, there is no angle and also no permission frame.
        if aim_frames:
            assert permission_frames and permission_frames[-1][1] == 0
        else:
            assert not permission_frames
        assert bridge.poll() is None
    finally:
        node.destroy_node()
        rclpy.shutdown()
        for p in processes:
            if p.poll() is None:
                p.send_signal(signal.SIGINT)
                try:
                    p.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    p.kill()
                    p.wait()
        for log in logs:
            log.close()
        os.close(master)
        os.close(slave)
