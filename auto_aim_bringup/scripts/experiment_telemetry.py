#!/usr/bin/env python3
"""Publish comparable controller angles, raw PnP rays and Chinese runtime diagnostics."""
from collections import deque
import json
import math
from pathlib import Path
import sys
import time

from ament_index_python.packages import get_package_prefix
sys.path.insert(0, str(Path(get_package_prefix('rm_aimer')) / 'lib/rm_aimer'))
from controller_angles import FeedbackSample, controller_targets, match_feedback

import rclpy
from rclpy.signals import SignalHandlerOptions
from auto_aim_interfaces.msg import AimCommand, Armors, GimbalFeedback, Target
from geometry_msgs.msg import PointStamped
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import Bool, String
import tf2_geometry_msgs
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class ExperimentTelemetry(Node):
    def __init__(self):
        super().__init__('experiment_telemetry')
        self.frame = self.declare_parameter('input_frame', 'pitch_joint').value
        self.offset = self.declare_parameter('pitch_raw_offset_rad', -0.001259736872589).value
        self.scale = self.declare_parameter('pitch_raw_scale', 1.023925824751).value
        self.yaw_sign = self.declare_parameter('yaw_raw_sign', 1.0).value
        self.max_age = self.declare_parameter('max_age', 0.2).value
        self.max_skew = self.declare_parameter('max_pair_skew', 0.05).value
        self.timeout = self.declare_parameter('observation_timeout', 1.0).value
        self.expect = {
            'image': self.declare_parameter('expect_vision', True).value,
            'target': self.declare_parameter('expect_target', True).value,
            'solution': self.declare_parameter('expect_aimer', True).value,
        }
        self.samples = deque(maxlen=200)
        self.target_id = None
        self.target_tracking = False
        self.solution_valid = False
        self.solution_reason = 'waiting_for_data'
        self.conversion_state = None
        self.started = time.monotonic()
        self.received = dict.fromkeys(self.expect, self.started)
        self.connected = False
        self.alive = False
        self.last_status = None
        self.pubs = {name: self.create_publisher(AimCommand, f'/experiment/angles/{name}', qos_profile_sensor_data)
                     for name in ('target', 'feedback', 'raw', 'unpredicted', 'solved', 'wire_target')}
        self.status_pub = self.create_publisher(String, '/experiment/status', 1)
        self.marker_pub = self.create_publisher(Marker, '/experiment/aim_direction', 10)
        self.buffer = Buffer(node=self)
        self.listener = TransformListener(self.buffer, self)
        self.create_subscription(GimbalFeedback, '/serial_bridge/feedback', self.feedback, qos_profile_sensor_data)
        self.create_subscription(Armors, '/detector/armors', self.raw, qos_profile_sensor_data)
        self.create_subscription(Target, '/tracker/target', self.target, qos_profile_sensor_data)
        self.create_subscription(AimCommand, '/controller_command_preview/command', self.command, qos_profile_sensor_data)
        self.create_subscription(AimCommand, '/aimer/aim_command', self.solved, qos_profile_sensor_data)
        self.create_subscription(AimCommand, '/experiment/unpredicted_local', self.unpredicted, qos_profile_sensor_data)
        self.create_subscription(String, '/serial_bridge/tx_event', self.wire, qos_profile_sensor_data)
        if self.expect['solution']:
            self.create_subscription(String, '/controller_command_preview/status', self.conversion_status, 1)
            self.create_subscription(String, '/aimer/solution', self.solution_status, qos_profile_sensor_data)
        self.create_subscription(Bool, '/serial_bridge/connected', lambda m: setattr(self, 'connected', m.data), 1)
        self.create_subscription(Bool, '/serial_bridge/feedback_alive', lambda m: setattr(self, 'alive', m.data), 1)
        self.create_timer(1.0, self.health)

    def publish(self, name, header, yaw, pitch):
        out = AimCommand()
        out.header = header
        out.valid = True
        out.yaw, out.pitch = float(yaw), float(pitch)
        self.pubs[name].publish(out)

    def feedback(self, message):
        stamp = seconds(message.header.stamp)
        if self.samples and stamp <= self.samples[-1].stamp:
            self.samples.clear()
        self.samples.append(FeedbackSample(stamp, message.yaw, message.pitch))
        self.publish('feedback', message.header, message.yaw, message.pitch)

    def absolute(self, name, header, yaw, pitch):
        sample = match_feedback(self.samples, seconds(header.stamp),
                                self.get_clock().now().nanoseconds * 1e-9,
                                self.max_age, self.max_skew)
        yaw, pitch = controller_targets(yaw, pitch, sample.yaw, sample.pitch,
                                        self.offset, self.scale, self.yaw_sign)
        out = AimCommand()
        out.header = header
        out.header.frame_id = 'controller_joint_targets_preview'
        self.publish(name, out.header, yaw, pitch)

    def target(self, message):
        self.received['target'] = time.monotonic()
        self.target_id = message.id if message.tracking else None
        self.target_tracking = message.tracking

    def raw(self, message):
        self.received['image'] = time.monotonic()
        # PnP plate with the tracked ID, nearest to image centre when multiple plates match.
        candidates = [a for a in message.armors if self.target_id is None or a.number == self.target_id]
        if not candidates:
            return
        armor = min(candidates, key=lambda a: a.distance_to_image_center)
        point = PointStamped(header=message.header, point=armor.pose.position)
        try:
            local = self.buffer.transform(point, self.frame, timeout=Duration(seconds=0.0))
            p = local.point
            self.absolute('raw', local.header, math.atan2(p.y, p.x),
                          math.atan2(p.z, math.hypot(p.x, p.y)))
        except (TransformException, ValueError) as exc:
            self.get_logger().warning(f'原始观测角暂不可用：{exc}', throttle_duration_sec=2.0)

    def unpredicted(self, message):
        if message.valid:
            try:
                self.absolute('unpredicted', message.header, message.yaw, message.pitch)
            except ValueError as exc:
                self.get_logger().warning(f'未预测角无法匹配反馈：{exc}', throttle_duration_sec=2.0)

    def command(self, message):
        if message.valid:
            self.pubs['target'].publish(message)

    def solved(self, message):
        self.received['solution'] = time.monotonic()
        self.solution_valid = message.valid
        marker = Marker()
        marker.header = message.header
        marker.ns, marker.id = 'aim_direction', 0
        marker.type = Marker.ARROW
        marker.action = Marker.ADD if message.valid else Marker.DELETE
        marker.scale.x, marker.scale.y, marker.scale.z = 1.0, 0.025, 0.025
        marker.color.r, marker.color.b, marker.color.a = 1.0, 1.0, 1.0
        # ROS pitch rotation is opposite to geometric elevation.
        hy, hp = message.yaw / 2, -message.pitch / 2
        marker.pose.orientation.x = -math.sin(hp) * math.sin(hy)
        marker.pose.orientation.y = math.sin(hp) * math.cos(hy)
        marker.pose.orientation.z = math.cos(hp) * math.sin(hy)
        marker.pose.orientation.w = math.cos(hp) * math.cos(hy)
        marker.lifetime = Duration(seconds=self.max_age).to_msg()
        self.marker_pub.publish(marker)
        if message.valid:
            self.pubs['solved'].publish(message)

    def wire(self, message):
        data = json.loads(message.data)
        out = AimCommand()
        out.header.stamp = Time(nanoseconds=data['ros_stamp_ns']).to_msg()
        out.header.frame_id = 'controller_joint_targets_preview'
        self.publish('wire_target', out.header, data['yaw_rad'], data['pitch_rad'])

    def solution_status(self, message):
        self.solution_reason = json.loads(message.data)['reason']

    def conversion_status(self, message):
        if message.data == self.conversion_state:
            return
        self.conversion_state = message.data
        if message.data == 'invalid_input_command' and (
                not self.target_tracking or self.solution_reason == 'anti_spin_gap_hold'):
            return
        reasons = {
            'waiting_for_data': '等待目标角和串口反馈',
            'candidate_unverified': '控制器目标角已生成',
            'data_timeout': '目标角或反馈超时',
            'invalid_input_command': '输入瞄准指令无效，请查看解算节点日志',
            'invalid_feedback': '串口反馈角无效',
            'input_frame_mismatch': '瞄准坐标系与角度转换配置不一致',
            'no_fresh_feedback': '没有可匹配的新反馈',
            'feedback_timestamp_mismatch': '图像与反馈时间戳不匹配',
            'command_timestamp_not_current': '目标图像已过期，请检查图像传输延迟和检测帧率',
        }
        text = '角度转换：' + reasons.get(message.data, message.data)
        # Humble caches severity per logging call site; keep the two sites distinct.
        if message.data in ('waiting_for_data', 'candidate_unverified'):
            self.get_logger().info(text)
        else:
            self.get_logger().warning(text)

    def health(self):
        issues = []
        waiting = []
        if not self.connected:
            issues.append('串口未连接，请查看串口节点的设备名、权限或占用错误')
        elif not self.alive:
            issues.append('串口已打开但未收到有效反馈，请检查下位机供电、协议和波特率')
        labels = {'image': '检测观测', 'target': '跟踪目标', 'solution': '瞄准解算'}
        now = time.monotonic()
        for key, expected in self.expect.items():
            if expected and now - self.received[key] > self.timeout:
                issues.append(f'{labels[key]}数据中断，请查看对应节点日志')
        if self.expect['target'] and not self.target_tracking:
            waiting.append('当前未锁定目标，等待识别到可用装甲板')
        if self.expect['solution'] and not self.solution_valid:
            if self.solution_reason == 'target_timeout':
                issues.append('目标数据超时，请检查检测/跟踪帧率和图像传输延迟')
            elif self.solution_reason == 'anti_spin_gap_hold':
                waiting.append('已锁中心择机点射中（空档自动停火待板）')
            elif self.solution_reason not in ('waiting_for_data', 'not_tracking'):
                issues.append(f'瞄准解算失败：{self.solution_reason}')
            elif not waiting:
                waiting.append('等待瞄准解算输出')
        status = '；'.join(issues + waiting) if issues or waiting else '实验数据正常'
        self.status_pub.publish(String(data=status))
        if status != self.last_status:
            if issues:
                self.get_logger().warning(status)
            else:
                self.get_logger().info(status)
            self.last_status = status


def main():
    # Let SIGINT unwind callbacks before node/context cleanup.
    rclpy.init(signal_handler_options=SignalHandlerOptions.SIGTERM)
    node = ExperimentTelemetry()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
