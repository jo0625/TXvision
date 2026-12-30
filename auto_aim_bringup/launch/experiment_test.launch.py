"""Direct serial experiment: YAML configuration, live telemetry and optional viewers."""
import json
import os
from pathlib import Path
import shlex

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from datetime import datetime
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def _start(context):
    project = Path(LaunchConfiguration('project_root').perform(context))
    config = Path(LaunchConfiguration('config').perform(context))
    try:
        settings = yaml.safe_load(config.read_text(encoding='utf-8'))
    except (OSError, yaml.YAMLError) as exc:
        raise RuntimeError(f'无法读取实验 YAML 配置 {config}：{exc}') from exc
    options = settings['experiment']['ros__parameters']
    template = project / options['single_armor_template']
    try:
        baseline = json.loads((template / 'runtime_paths.json').read_text())
        preview_path = template / baseline['preview_params']
        preview_document = yaml.safe_load(preview_path.read_text())
        aimer_params = yaml.safe_load(
            (template / baseline['aimer_params']).read_text())['aimer']['ros__parameters']
    except (OSError, yaml.YAMLError, json.JSONDecodeError) as exc:
        raise RuntimeError(f'无法读取命令行单装甲板基线：{exc}') from exc
    tracker_root = Path(baseline['tracker_root'])
    serial_only = LaunchConfiguration('serial_only').perform(context).lower() == 'true'
    fire_permission_enabled = (
        str(context.launch_configurations.get('fire_permission', 'true')).lower() == 'true')
    fire_control_config = (Path(get_package_share_directory('rm_fire_control'))
                           / 'config' / 'fire_control.yaml')
    share = Path(get_package_share_directory('auto_aim_bringup'))

    def path(key):
        # Resolving interpreter symlinks would bypass the virtualenv's site-packages.
        return os.path.abspath(project / options[key])

    def params(node):
        return settings[node]['ros__parameters']

    def enabled(key):
        return options[key] and not serial_only

    motion_model = params('armor_tracker')['tracker'].get('motion_model', 'rotating')
    tracker_params_base = (
        baseline['tracker_params_rotating']
        if motion_model == 'rotating'
        else baseline['tracker_params']
    )
    actions = [LogInfo(msg=(
        f"使用实验基线：{template}；运动模型={motion_model}；Tracker={tracker_root}；"
        f"TF={baseline['tf_params']}；串口 {params('serial_bridge')['command_rate']} Hz；"
        f"相机请求 {params('hik_camera')['frame_rate']} FPS"))]

    def add(package, executable, name, parameters, critical=True, **kwargs):
        node = Node(package=package, executable=executable, name=name, output='screen',
                    parameters=parameters, **kwargs)
        actions.append(node)
        if critical:
            def exited(event, launch_context):
                if launch_context.is_shutdown:
                    return []
                reason = f'实验节点 {name} 已退出，退出码 {event.returncode}；请查看上方错误。'
                # Humble launch reports this failure and shuts down the remaining nodes.
                raise RuntimeError(reason)
            actions.append(RegisterEventHandler(OnProcessExit(target_action=node, on_exit=exited)))

    serial_params = params('serial_bridge').copy()
    if serial_only:
        serial_params['receive_only'] = True
    if fire_permission_enabled:
        initial_fire_enabled = bool(options.get('enable_fire', True))
        add('rm_fire_control', 'fire_permission_node.py', 'fire_permission_control',
            [str(fire_control_config), {'enabled': initial_fire_enabled}])
    add('rm_serial_driver', 'serial_bridge_node.py', 'serial_bridge', [
        str(project / 'rm_serial_driver/config/serial_bridge.yaml'), serial_params],
        remappings=[('/serial_bridge/aim_command', '/controller_command_preview/command')])
    add('rm_serial_driver', 'gimbal_tf_broadcaster.py', 'gimbal_tf', [baseline['tf_params']])

    if enabled('start_camera'):
        add('hik_camera', 'hik_camera_node', 'hik_camera', [path('camera_params'), params('hik_camera'), {'publish_bayer': True}])
    if enabled('start_detector'):
        resolved_model = Path(path('model_path'))
        if not resolved_model.exists():
            fallback_pt = project / 'deployment/yolo_v8_gray140_candidate_20260826/model.pt'
            if fallback_pt.exists():
                resolved_model = fallback_pt
        det_overrides = {
            'model': str(resolved_model),
            'publish_debug': options['start_rviz'],
            'diagnostics_period': 1000000,
        }
        if options.get('detector_device'):
            det_overrides['device'] = str(options['detector_device'])
        add('yolo_armor_detector', 'yolo_armor_detector_node.py', 'yolo_armor_detector', [
            path('detector_params'), det_overrides],
            prefix=[shlex.quote(path('detector_python'))])
    if enabled('start_tracker'):
        tracker_bin = tracker_root / 'install/armor_tracker/lib/armor_tracker/armor_tracker_node'
        if tracker_bin.is_file():
            add(None, str(tracker_bin),
                'armor_tracker', [tracker_params_base, params('armor_tracker')],
                remappings=[('/tracker/target', '/tracker/raw_target')],
                additional_env={'LD_LIBRARY_PATH': str(tracker_root / 'install/armor_tracker/lib')
                                + os.pathsep + os.environ.get('LD_LIBRARY_PATH', '')})
        else:
            add('armor_tracker', 'armor_tracker_node',
                'armor_tracker', [tracker_params_base, params('armor_tracker')],
                remappings=[('/tracker/target', '/tracker/raw_target')])
        add('auto_aim_safety', 'target_watchdog_node.py', 'target_watchdog', [{
            'input_topic': '/tracker/raw_target', 'output_topic': '/tracker/target'}])
    if enabled('start_aimer'):
        aimer_params.update(preview_document['aimer']['ros__parameters'])
        aimer_params.update(params('aimer'))
        aimer_script = str(project / 'auto_aim_bringup/scripts/experiment_single_armor_aimer.py')
        aimer_env = {'EXPERIMENT_SINGLE_ARMOR_TEMPLATE': str(template.resolve())}
        add(None, '/usr/bin/python3', 'aimer', [aimer_params],
            arguments=[aimer_script], additional_env=aimer_env)
        add('rm_aimer', 'controller_command_preview.py', 'controller_command_preview', [
            str(preview_path), {'publish_diagnostics': True}])
        # Same EKF target, with neither prediction nor gravity compensation.
        unpredicted = dict(aimer_params, prediction_time=0.0, ballistics_enabled=False,
                           anti_spin_fire_window_deg=0.0,
                           output_topic='/experiment/unpredicted_local',
                           fire_window_topic='/experiment/unpredicted_fire_window',
                           publish_diagnostics=False)
        add(None, '/usr/bin/python3', 'unpredicted_aimer', [unpredicted],
            arguments=[aimer_script], additional_env=aimer_env)
    add('auto_aim_bringup', 'experiment_telemetry.py', 'experiment_telemetry', [
        str(preview_path), params('experiment_telemetry'), {
            'expect_vision': enabled('start_detector'),
            'expect_target': enabled('start_tracker'),
            'expect_aimer': enabled('start_aimer'),
            **yaml.safe_load(Path(str(preview_path)).read_text())['controller_command_preview']['ros__parameters'],
        }])
    if enabled('start_motion'):
        add('auto_aim_bringup', 'experiment_motion.py', 'experiment_motion', [])
    if options['start_rviz']:
        add('auto_aim_bringup', 'experiment_rviz', 'experiment_rviz', [], critical=False,
            arguments=['-d', str(share / 'rviz/experiment_test.rviz')])
    if options['start_plotjuggler']:
        add('auto_aim_bringup', 'experiment_plotjuggler.py', 'experiment_plotjuggler', [], critical=False,
            arguments=['--nosplash', '--layout', str(share / 'plotjuggler/experiment.xml')])
    if options.get('record_rosbag', False) and LaunchConfiguration('record_bag').perform(context).lower() != 'false':
        ws_root = project.parents[1] if project.parent.name == 'src' else project
        runs_dir = ws_root / 'runs'
        runs_dir.mkdir(parents=True, exist_ok=True)
        bag_out = runs_dir / ('exp_bag_' + datetime.now().strftime('%Y%m%d_%H%M%S'))
        qos_yaml = template / 'rosbag_qos.yaml'
        bag_topics = list(yaml.safe_load(qos_yaml.read_text(encoding='utf-8')))
        bag_cmd = [
            '/opt/ros/humble/bin/ros2', 'bag', 'record',
            '--storage', 'sqlite3', '--output', str(bag_out),
            '--max-cache-size', str(8 * 1024 * 1024),
            '--qos-profile-overrides-path', str(qos_yaml),
            *bag_topics,
        ]
        actions.append(LogInfo(msg=f'自动保存 rosbag 诊断记录包：{bag_out}'))
        actions.append(ExecuteProcess(cmd=bag_cmd, output='screen'))
    return actions


def generate_launch_description():
    project = str(Path(__file__).resolve().parents[2])
    return LaunchDescription([
        DeclareLaunchArgument('project_root', default_value=project),
        DeclareLaunchArgument('config', default_value=str(Path(project) / 'auto_aim_bringup/params/experiment.yaml')),
        DeclareLaunchArgument('serial_only', default_value='false',
                              description='仅打开串口接收反馈；完整模式直接连接瞄准角发送。'),
        DeclareLaunchArgument('fire_permission', default_value='true',
                              description='启用独立发射许可节点；关闭后只保持瞄准，固件禁止视觉自动发射。'),
        DeclareLaunchArgument('record_bag', default_value='true',
                              description='是否按配置自动录制数值话题 rosbag 记录包。'),
        OpaqueFunction(function=_start),
    ])
