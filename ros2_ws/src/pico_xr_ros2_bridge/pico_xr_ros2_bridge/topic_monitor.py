#!/usr/bin/env python3
from __future__ import annotations

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from beta_interface.msg import GripperPoseStamped


class TopicMonitor(Node):
    """Minimal receiver used to verify Unity-to-ROS 2 communication."""

    def __init__(self) -> None:
        super().__init__('pico_xr_topic_monitor')
        self.create_subscription(PoseStamped, '/head_pose', self._head_cb, 10)
        self.create_subscription(GripperPoseStamped, '/left_pose', self._left_cb, 10)
        self.create_subscription(GripperPoseStamped, '/right_pose', self._right_cb, 10)
        self.get_logger().info('Monitoring /head_pose, /left_pose and /right_pose')

    def _head_cb(self, msg: PoseStamped) -> None:
        p = msg.pose.position
        self.get_logger().info(f'head  xyz=({p.x:.3f}, {p.y:.3f}, {p.z:.3f})', throttle_duration_sec=1.0)

    def _left_cb(self, msg: GripperPoseStamped) -> None:
        p = msg.pose.position
        self.get_logger().info(
            f'left  xyz=({p.x:.3f}, {p.y:.3f}, {p.z:.3f}) gripper={msg.gripper_state}',
            throttle_duration_sec=1.0,
        )

    def _right_cb(self, msg: GripperPoseStamped) -> None:
        p = msg.pose.position
        self.get_logger().info(
            f'right xyz=({p.x:.3f}, {p.y:.3f}, {p.z:.3f}) gripper={msg.gripper_state}',
            throttle_duration_sec=1.0,
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TopicMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
