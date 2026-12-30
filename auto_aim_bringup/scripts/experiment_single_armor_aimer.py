#!/usr/bin/env python3
"""Reuse the command-line single-plate aimer and its dedicated TF receiver."""
import math
import os
from pathlib import Path
import sys

import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions


def make_aimer_class(template):
    # Separate processes allow the baseline snapshot to own its module imports.
    sys.path.insert(0, str(template))
    from aimer_validation import node_class

    baseline_aimer = node_class(None, topology='dedicated')

    class ExperimentSingleArmorAimer(baseline_aimer):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            self.add_on_set_parameters_callback(self.validate_tuning)
            self.get_logger().info('已加载瞄准解算算法（兼容整车旋转与单板）；TF 独立线程接收。')

        def validate_tuning(self, parameters):
            for parameter in parameters:
                if parameter.name in ('prediction_time', 'projectile_speed', 'anti_spin_v_yaw_thres'):
                    value = parameter.value
                    positive = parameter.name in ('projectile_speed', 'anti_spin_v_yaw_thres')
                    if not math.isfinite(value) or value < 0 or (positive and value == 0):
                        return SetParametersResult(
                            successful=False, reason='提前量必须非负，弹速与反陀螺阈值必须大于零，且均须有限')
                elif parameter.name == 'anti_spin_max_track_angle_deg':
                    value = parameter.value
                    if not math.isfinite(value) or not 0.0 <= value < 45.0:
                        return SetParametersResult(
                            successful=False, reason='反陀螺跟板角窗必须在 [0, 45) 度范围内')
                elif parameter.name == 'anti_spin_fire_window_deg':
                    value = parameter.value
                    if not math.isfinite(value) or not 0.0 <= value <= 45.0:
                        return SetParametersResult(
                            successful=False, reason='点射开火相位半窗必须在 [0, 45] 度范围内')
                elif parameter.name == 'anti_spin_height_mode':
                    if parameter.value not in ('all', 'low_only', 'high_only'):
                        return SetParametersResult(
                            successful=False, reason='高低板策略必须为 all、low_only 或 high_only')
                elif parameter.name in ('yaw_offset_deg', 'pitch_offset_deg'):
                    value = parameter.value
                    if not math.isfinite(value) or abs(value) > 25.0:
                        return SetParametersResult(
                            successful=False, reason='准星微调补偿必须在 [-25, 25] 度范围内')
            return SetParametersResult(successful=True)

        def target_callback(self, target):
            self.prediction_time = float(self.get_parameter('prediction_time').value)
            self.projectile_speed = float(self.get_parameter('projectile_speed').value)
            return super().target_callback(target)

        def warn_throttled(self, message):
            return super().warn_throttled('瞄准解算提示：' + message)

    return ExperimentSingleArmorAimer


def main():
    template = Path(os.environ['EXPERIMENT_SINGLE_ARMOR_TEMPLATE'])
    aimer_class = make_aimer_class(template)
    rclpy.init(signal_handler_options=SignalHandlerOptions.SIGTERM)
    executor = SingleThreadedExecutor()
    node = None
    try:
        node = aimer_class()
        executor.add_node(node)
        while rclpy.ok():
            executor.spin_once(timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        if node is not None:
            # The baseline class joins its dedicated TF executor before cleanup.
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
