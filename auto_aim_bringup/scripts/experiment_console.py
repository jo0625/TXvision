#!/usr/bin/env python3
"""Chinese experiment launcher and YAML-backed live R/Q tuning panel."""
import argparse
import math
import os
from pathlib import Path
import queue
import signal
import subprocess
import threading
import tkinter as tk
from tkinter import ttk, scrolledtext

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from experiment_parameters import ParameterClient
from std_msgs.msg import String
import yaml


MOTION_MODELS = ('rotating', 'single_armor')
HEIGHT_MODES = ('low_only', 'all', 'high_only')
TUNING = (
    ('armor_tracker', 'tracker.temp_lost_match_distance_growth', 'TEMP_LOST 门限扩展速率 (m/s，重启生效)'),
    ('armor_tracker', 'tracker.temp_lost_max_match_distance', 'TEMP_LOST 最大关联距离 (m，重启生效)'),
    ('armor_tracker', 'ekf.sigma2_q_xyz_max', 'Q 平移加速度方差上限 (m²/s⁴，重启生效)'),
    ('armor_tracker', 'ekf.sigma2_q_xyz_min', 'Q 平移加速度方差下限 (m²/s⁴，重启生效)'),
    ('armor_tracker', 'ekf.sigma2_q_yaw_max', 'Q 旋转角加速度方差上限 (rad²/s⁴，重启生效)'),
    ('armor_tracker', 'ekf.sigma2_q_yaw_min', 'Q 旋转角加速度方差下限 (rad²/s⁴，重启生效)'),
    ('armor_tracker', 'ekf.sigma2_q_r', 'Q 半径过程噪声系数 (重启生效)'),
    ('armor_tracker', 'ekf.r_xyz_factor', 'R 位置系数（重启生效）'),
    ('armor_tracker', 'ekf.r_xyz_min', 'R 位置方差下限 (m²，重启生效)'),
    ('armor_tracker', 'ekf.r_yaw', 'R 朝向角方差 (rad²，重启生效)'),
    ('aimer', 'prediction_time', '总提前量+拨弹延迟 (s，打后沿调大/前沿调小，在线生效)'),
    ('aimer', 'anti_spin_fire_window_deg', '点射开火相位半窗 (°，14=过板才打/0=一直连发，在线生效)'),
    ('aimer', 'anti_spin_max_track_angle_deg', '反陀螺微跟板角窗 (°，1.5=过板微跟/0=纯锁死，在线生效)'),
    ('aimer', 'anti_spin_v_yaw_thres', '反陀螺触发角速度阈值 (rad/s，在线生效)'),
    ('aimer', 'yaw_offset_deg', '准星左右微调 (°，+往左修 / -往右修，在线生效)'),
    ('aimer', 'pitch_offset_deg', '准星高低微调 (°，+往上抬 / -往下压，在线生效)'),
    ('aimer', 'projectile_speed', '弹速 (m/s，在线生效)'),
)
SWITCHES = (
    ('start_camera', '海康相机'), ('start_detector', 'YOLO 检测'),
    ('start_tracker', 'EKF 跟踪'), ('start_aimer', '瞄准解算及角度发送'),
    ('start_motion', '速度 / 加速度波形'), ('start_rviz', 'RViz 图像 / TF / 朝向'),
    ('start_plotjuggler', 'PlotJuggler 实时波形'),
    ('record_rosbag', '自动保存 rosbag 记录包 (runs/)'),
)


ERROR_MARKERS = (
    '[ERROR]', '[FATAL]', 'Traceback (most recent call last):', 'Error:', 'Exception:',
    '失败', '异常退出', '无法', '被拒绝', '已断开', '中断', '超时', '不可用',
)
ERROR_COLOR = '#c62828'


def is_error_message(text):
    return any(marker in text for marker in ERROR_MARKERS)


def get_value(config, node, key):
    value = config[node]['ros__parameters']
    for part in key.split('.'):
        value = value[part]
    return value


def set_value(config, node, key, value):
    mapping = config[node]['ros__parameters']
    parts = key.split('.')
    for part in parts[:-1]:
        mapping = mapping[part]
    mapping[parts[-1]] = value


class ExperimentConsole:
    def __init__(self, window, project, config):
        self.window, self.project, self.path = window, project, config
        self.config = yaml.safe_load(config.read_text(encoding='utf-8'))
        self.node = Node('experiment_console')
        self.clients = {'aimer': ParameterClient(self.node, 'aimer')}
        self.fire_client = ParameterClient(self.node, 'fire_permission_control')
        self.pending = []
        self.process = None
        self.closing = False
        self.lines = queue.Queue()
        window.title('自瞄实验测试 [V4 固定底座点射防飘版] · 整车旋转 / 高低板锁层 / 预测调参')
        window.geometry('1120x980')
        frame = ttk.Frame(window, padding=12)
        frame.pack(fill='both', expand=True)
        ttk.Label(frame, text=f'配置：{config}', wraplength=1000).pack(anchor='w')
        ttk.Label(frame, text='默认整车旋转 9 维 EKF（可切换单板对照） · 200 Hz 串口 / 请求 240 FPS · 模型与 R/Q 保存后重启生效',
                  wraplength=1000).pack(anchor='w')
        port_row = ttk.Frame(frame)
        port_row.pack(fill='x', pady=8)
        self.port = tk.StringVar(value=get_value(self.config, 'serial_bridge', 'port'))
        self.baud = tk.StringVar(value=str(get_value(self.config, 'serial_bridge', 'baud')))
        self.motion_model = tk.StringVar(value=get_value(self.config, 'armor_tracker', 'tracker.motion_model'))
        ttk.Label(port_row, text='串口').pack(side='left')
        ttk.Entry(port_row, textvariable=self.port, width=22).pack(side='left', padx=6)
        ttk.Label(port_row, text='波特率').pack(side='left')
        ttk.Entry(port_row, textvariable=self.baud, width=10).pack(side='left', padx=6)
        ttk.Label(port_row, text='运动模型').pack(side='left', padx=(8, 0))
        ttk.Combobox(port_row, textvariable=self.motion_model, values=MOTION_MODELS,
                     state='readonly', width=14).pack(side='left', padx=6)
        self.rx_only = tk.BooleanVar(value=get_value(self.config, 'serial_bridge', 'receive_only'))
        ttk.Checkbutton(port_row, text='只接收反馈', variable=self.rx_only).pack(side='left', padx=8)
        self.stationary_center = tk.BooleanVar(
            value=bool(self.config['armor_tracker']['ros__parameters']['tracker'].get('stationary_center', True)))
        ttk.Checkbutton(port_row, text='固定底座(防飘)', variable=self.stationary_center).pack(side='left', padx=6)
        self.height_mode = tk.StringVar(
            value=str(self.config['aimer']['ros__parameters'].get('anti_spin_height_mode', 'low_only')))
        ttk.Label(port_row, text='高低板锁层').pack(side='left', padx=(6, 0))
        ttk.Combobox(port_row, textvariable=self.height_mode, values=HEIGHT_MODES,
                     state='readonly', width=10).pack(side='left', padx=4)
        group = ttk.LabelFrame(frame, text='完整测试启动节点（修改后重新启动）', padding=6)
        group.pack(fill='x')
        self.switches = {}
        for i, (key, label) in enumerate(SWITCHES):
            value = tk.BooleanVar(value=get_value(self.config, 'experiment', key))
            self.switches[key] = value
            ttk.Checkbutton(group, text=label, variable=value).grid(row=i // 3, column=i % 3, sticky='w', padx=12)
        tuning = ttk.LabelFrame(frame, text='整车旋转 / 单板模型调参（模型与 R/Q 重启生效；提前量、弹速可在线应用）', padding=8)
        tuning.pack(fill='x', pady=8)
        self.entries = {}
        for row, (name, key, label) in enumerate(TUNING):
            value = tk.StringVar(value=str(get_value(self.config, name, key)))
            self.entries[name, key] = value
            ttk.Label(tuning, text=label).grid(row=row, column=0, sticky='w')
            ttk.Entry(tuning, textvariable=value, width=20).grid(row=row, column=1, padx=12, pady=2)
            ttk.Label(tuning, text=key).grid(row=row, column=2, sticky='w')
        buttons = ttk.Frame(frame)
        buttons.pack(fill='x', pady=5)
        for text, command in (
                ('仅串口测试', lambda: self.start(True)),
                ('启动完整测试', lambda: self.start(False)),
                ('停止并释放串口', self.stop),
                ('保存 YAML', self.save), ('保存并在线应用瞄准/点射参数', self.apply)):
            ttk.Button(buttons, text=text, command=command).pack(side='left', padx=4)
        self.enable_fire = tk.BooleanVar(
            value=bool(self.config['experiment']['ros__parameters'].get('enable_fire', True)))
        ttk.Checkbutton(
            buttons,
            text='允许视觉发弹（实时生效）',
            variable=self.enable_fire,
            command=self.on_fire_toggle,
        ).pack(side='left', padx=(14, 4))
        self.fire_badge = ttk.Label(buttons, text='')
        self.fire_badge.pack(side='left', padx=4)
        self._update_fire_badge()
        self.status = tk.StringVar(value='等待启动；完整测试直接向串口发送解算角。仅串口测试只接收反馈。')
        self.status_label = ttk.Label(frame, textvariable=self.status, wraplength=1000)
        self.status_label.pack(fill='x', pady=8)
        self.status.trace_add('write', lambda *_: self.status_label.configure(
            foreground=ERROR_COLOR if is_error_message(self.status.get()) else ''))
        self.log = scrolledtext.ScrolledText(frame, height=12, state='disabled', font=('monospace', 10))
        self.log.tag_configure('error', foreground=ERROR_COLOR)
        self.log.pack(fill='both', expand=True)
        self.node.create_subscription(String, '/experiment/status', lambda m: self.status.set(m.data), 1)
        window.protocol('WM_DELETE_WINDOW', self.close)
        window.after(50, self.tick)

    def append(self, text):
        self.log.configure(state='normal')
        tags = ('error',) if is_error_message(text) else ()
        self.log.insert('end', text.rstrip() + '\n', tags)
        self.log.see('end')
        self.log.configure(state='disabled')

    def save(self):
        try:
            motion_model = self.motion_model.get()
            if motion_model not in MOTION_MODELS:
                raise ValueError(f'tracker.motion_model 必须为 {MOTION_MODELS} 之一')
            values = {(name, key): float(var.get()) for (name, key), var in self.entries.items()}
            for (name, key), value in values.items():
                if key in ('yaw_offset_deg', 'pitch_offset_deg'):
                    if not math.isfinite(value) or abs(value) > 25.0:
                        raise ValueError(f'{key} 必须在 [-25, 25] 度范围内')
                    continue
                positive = key in ('ekf.r_xyz_min', 'ekf.r_yaw', 'projectile_speed', 'anti_spin_v_yaw_thres')
                if not math.isfinite(value) or value < 0 or (positive and value == 0):
                    raise ValueError(f'{key} 必须为有限的' + ('正数' if positive else '非负数'))
            if values['aimer', 'anti_spin_fire_window_deg'] > 45.0:
                raise ValueError('anti_spin_fire_window_deg 必须在 [0, 45] 度范围内')
            if values['aimer', 'anti_spin_max_track_angle_deg'] >= 45.0:
                raise ValueError('anti_spin_max_track_angle_deg 必须小于 45 度')
            if values['armor_tracker', 'tracker.temp_lost_max_match_distance'] < get_value(
                    self.config, 'armor_tracker', 'tracker.max_match_distance'):
                raise ValueError('tracker.temp_lost_max_match_distance 必须 >= tracker.max_match_distance')
            if values['armor_tracker', 'ekf.sigma2_q_xyz_max'] < values['armor_tracker', 'ekf.sigma2_q_xyz_min']:
                raise ValueError('ekf.sigma2_q_xyz_max 必须 >= ekf.sigma2_q_xyz_min')
            if values['armor_tracker', 'ekf.sigma2_q_yaw_max'] < values['armor_tracker', 'ekf.sigma2_q_yaw_min']:
                raise ValueError('ekf.sigma2_q_yaw_max 必须 >= ekf.sigma2_q_yaw_min')
            baud = int(self.baud.get())
            if baud <= 0:
                raise ValueError('波特率必须大于 0')
            set_value(self.config, 'armor_tracker', 'tracker.motion_model', motion_model)
            set_value(self.config, 'armor_tracker', 'tracker.stationary_center', self.stationary_center.get())
            if self.height_mode.get() not in HEIGHT_MODES:
                raise ValueError(f'anti_spin_height_mode 必须为 {HEIGHT_MODES} 之一')
            set_value(self.config, 'aimer', 'stationary_center', self.stationary_center.get())
            set_value(self.config, 'aimer', 'anti_spin_height_mode', self.height_mode.get())
            for (name, key), value in values.items():
                set_value(self.config, name, key, value)
            set_value(self.config, 'serial_bridge', 'port', self.port.get())
            set_value(self.config, 'serial_bridge', 'baud', baud)
            set_value(self.config, 'serial_bridge', 'receive_only', self.rx_only.get())
            for key, value in self.switches.items():
                set_value(self.config, 'experiment', key, value.get())
            set_value(self.config, 'experiment', 'enable_fire', bool(self.enable_fire.get()))
            self.path.write_text(yaml.safe_dump(self.config, allow_unicode=True, sort_keys=False), encoding='utf-8')
        except (ValueError, OSError) as exc:
            self.append(f'配置保存失败：{exc}')
            return False
        self.append(f'已保存配置：{self.path}')
        return True

    def _update_fire_badge(self):
        if self.enable_fire.get():
            self.fire_badge.configure(text='[当前：允许发弹]', foreground='#2e7d32')
        else:
            self.fire_badge.configure(text='[当前：仅瞄准/禁发]', foreground=ERROR_COLOR)

    def on_fire_toggle(self):
        enabled = bool(self.enable_fire.get())
        self._update_fire_badge()
        set_value(self.config, 'experiment', 'enable_fire', enabled)
        try:
            self.path.write_text(yaml.safe_dump(self.config, allow_unicode=True, sort_keys=False), encoding='utf-8')
        except OSError as exc:
            self.append(f'发弹开关写入配置失败：{exc}')
        if self.fire_client.services_are_ready():
            self.pending.append((
                'fire_permission_control',
                self.fire_client.set_parameters_atomically([Parameter('enabled', value=enabled)]),
            ))
            self.append('已在线切换发弹开关：' + ('允许视觉自动发弹' if enabled else '仅瞄准，禁止发弹'))
        else:
            self.append('发弹开关已保存（启动测试时生效）：' + ('允许视觉自动发弹' if enabled else '仅瞄准，禁止发弹'))

    def apply(self):
        if not self.save():
            return
        self.append('R/Q 已保存；命令行版跟踪器在启动时读取，停止后重新启动生效。')
        for name, client in self.clients.items():
            if not client.services_are_ready():
                self.append(f'{name} 未启动，参数已保存，将在下次启动时生效。')
                continue
            parameters = [Parameter(key, value=float(var.get()))
                          for (node, key), var in self.entries.items() if node == name]
            self.pending.append((name, client.set_parameters_atomically(parameters)))
        if self.fire_client.services_are_ready():
            self.pending.append((
                'fire_permission_control',
                self.fire_client.set_parameters_atomically(
                    [Parameter('enabled', value=bool(self.enable_fire.get()))]),
            ))

    def start(self, serial_only):
        if self.process is not None:
            self.append('实验正在运行，请先停止。')
            return
        if not self.save():
            return
        # The stop button signals only launch; it must forward SIGINT to its children.
        args = ['ros2', 'launch', '--noninteractive', 'auto_aim_bringup', 'experiment_test.launch.py',
                f'project_root:={self.project}', f'config:={self.path}',
                f'serial_only:={str(serial_only).lower()}']
        try:
            self.process = subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                            text=True, start_new_session=True)
        except OSError as exc:
            self.append(f'启动失败：{exc}')
            return
        process = self.process
        def read_log():
            for line in process.stdout:
                self.lines.put(line)
            process.stdout.close()
        threading.Thread(target=read_log, daemon=True).start()
        self.append('已启动：' + ('仅串口接收测试' if serial_only else '完整实验测试'))
        if self.switches['start_plotjuggler'].get():
            self.append('PlotJuggler：在 Start Streaming 提示中选 Yes，再在 ROS2 话题窗口点击 Start；实验话题已预选。')

    def stop(self):
        if self.process is not None and self.process.poll() is None:
            self.process.send_signal(signal.SIGINT)
            self.status.set('正在停止节点并释放串口…')

    def close(self):
        self.closing = True
        self.stop()

    def tick(self):
        rclpy.spin_once(self.node, timeout_sec=0)
        while not self.lines.empty():
            self.append(self.lines.get_nowait())
        remaining = []
        for name, future in self.pending:
            if not future.done():
                remaining.append((name, future))
            elif future.exception() is not None:
                self.append(f'{name} 在线应用失败：{future.exception()}')
            else:
                result = future.result().result
                self.append(f'{name}：' + ('参数已在线生效' if result.successful else f'参数被拒绝：{result.reason}'))
        self.pending = remaining
        if self.process is not None and self.process.poll() is not None:
            code = self.process.returncode
            if code == 0:
                self.append('实验已停止，退出码 0。')
                self.status.set('实验已停止。')
            else:
                self.append(f'实验异常退出，退出码 {code}；请查看日志中的首个错误。')
                self.status.set('实验运行失败；错误详情见日志。')
            self.process = None
        if self.closing and self.process is None:
            self.node.destroy_node()
            rclpy.shutdown()
            self.window.destroy()
            return
        self.window.after(50, self.tick)


def main():
    parser = argparse.ArgumentParser(description='自瞄实验测试调参面板')
    parser.add_argument('--project-root', type=Path, default=Path(__file__).resolve().parents[2])
    parser.add_argument('--config', type=Path)
    args = parser.parse_args()
    config = args.config or args.project_root / 'auto_aim_bringup/params/experiment.yaml'
    # Tk owns the main loop: keep ROS alive until all children and the panel close.
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    window = tk.Tk()
    console = ExperimentConsole(window, args.project_root.resolve(), config.resolve())
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, lambda *_: console.close())
    window.mainloop()


if __name__ == '__main__':
    main()
