#!/usr/bin/env python3
"""Optional EKF centre velocity and finite-difference acceleration channels."""
import math

import rclpy
from rclpy.signals import SignalHandlerOptions
from auto_aim_interfaces.msg import Target
from geometry_msgs.msg import Vector3Stamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float64


class MotionDifference:
    def __init__(self):
        self.previous = None

    def update(self, target):
        if not target.tracking:
            self.previous = None
            return None
        stamp = target.header.stamp.sec + target.header.stamp.nanosec * 1e-9
        velocity = (target.velocity.x, target.velocity.y, target.velocity.z, target.v_yaw)
        current = (target.id, target.header.frame_id, stamp, velocity)
        previous, self.previous = self.previous, current
        if previous is None or previous[:2] != current[:2]:
            return None
        dt = stamp - previous[2]
        if dt <= 0:
            return None
        return tuple((v - old) / dt for v, old in zip(velocity, previous[3]))


class ExperimentMotion(Node):
    def __init__(self):
        super().__init__('experiment_motion')
        self.difference = MotionDifference()
        self.vector_pubs = {name: self.create_publisher(Vector3Stamped, f'/experiment/motion/{name}', qos_profile_sensor_data)
                            for name in ('velocity', 'acceleration')}
        self.scalar_pubs = {name: self.create_publisher(Float64, f'/experiment/motion/{name}', qos_profile_sensor_data)
                            for name in ('speed_xy', 'yaw_rate', 'yaw_acceleration')}
        self.create_subscription(Target, '/tracker/target', self.target, qos_profile_sensor_data)

    def target(self, target):
        acceleration = self.difference.update(target)
        if not target.tracking:
            return
        self.vector_pubs['velocity'].publish(Vector3Stamped(header=target.header, vector=target.velocity))
        self.scalar_pubs['speed_xy'].publish(Float64(data=math.hypot(target.velocity.x, target.velocity.y)))
        self.scalar_pubs['yaw_rate'].publish(Float64(data=target.v_yaw))
        if acceleration is not None:
            out = Vector3Stamped(header=target.header)
            out.vector.x, out.vector.y, out.vector.z = acceleration[:3]
            self.vector_pubs['acceleration'].publish(out)
            self.scalar_pubs['yaw_acceleration'].publish(Float64(data=acceleration[3]))


def main():
    # Let SIGINT unwind callbacks before node/context cleanup.
    rclpy.init(signal_handler_options=SignalHandlerOptions.SIGTERM)
    node = ExperimentMotion()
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
