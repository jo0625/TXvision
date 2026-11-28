"""Direct serial experiment: YAML configuration, live telemetry and optional viewers."""
import json
import os
from pathlib import Path
import shlex

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, RegisterEventHandler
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
    add('rm_serial_driver', 'serial_bridge_node.py', 'serial_bridge', [
        str(project / 'rm_serial_driver/config/serial_bridge.yaml'), serial_params],
        remappings=[('/serial_bridge/aim_command', '/controller_command_preview/command')])
    add('rm_serial_driver', 'gimbal_tf_broadcaster.py', 'gimbal_tf', [baseline['tf_params']])

    if enabled('start_camera'):
        add('hik_camera', 'hik_camera_node', 'hik_camera', [path('camera_params'), params('hik_camera'), {'publish_bayer': True}])
    if enabled('start_detector'):
        add('yolo_armor_detector', 'yolo_armor_detector_node.py', 'yolo_armor_detector', [
            path('detector_params'), {'model': path('model_path'), 'publish_debug': options['start_rviz'], 'diagnostics_period': 1000000}],
            prefix=[shlex.quote(path('detector_python'))])
    if enabled('start_tracker'):
        add(None, str(tracker_root / 'install/armor_tracker/lib/armor_tracker/armor_tracker_node'),
            'armor_tracker', [tracker_params_base, params('armor_tracker')],
            remappings=[('/tracker/target', '/tracker/raw_target')],
            additional_env={'LD_LIBRARY_PATH': str(tracker_root / 'install/armor_tracker/lib')
                            + os.pathsep + os.environ.get('LD_LIBRARY_PATH', '')})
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
                           output_topic='/experiment/unpredicted_local', publish_diagnostics=False)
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
    return actions


def generate_launch_description():
    project = str(Path(__file__).resolve().parents[2])
    return LaunchDescription([
        DeclareLaunchArgument('project_root', default_value=project),
        DeclareLaunchArgument('config', default_value=str(Path(project) / 'auto_aim_bringup/params/experiment.yaml')),
        DeclareLaunchArgument('serial_only', default_value='false',
                              description='仅打开串口接收反馈；完整模式直接连接瞄准角发送。'),
        OpaqueFunction(function=_start),
    ])
