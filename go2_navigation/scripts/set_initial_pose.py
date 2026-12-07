#!/usr/bin/env python3
"""在 AMCL 激活后发布一次初始位姿。

为什么需要：AMCL 要收到初始位姿才会广播 map→odom。没有它，RViz 会报
"Frame [map] does not exist"，地图和雷达都不显示。

由 nav2.launch.py 启动，坐标来自 spawn 参数（world_init_x / world_init_y /
world_init_heading），保证「机器人出生在哪」和「AMCL 认为自己在哪」同源。
"""

import math
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from rclpy.node import Node

COVARIANCE = [
    0.25, 0.0, 0.0, 0.0, 0.0, 0.0,
    0.0, 0.25, 0.0, 0.0, 0.0, 0.0,
    0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
    0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
    0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
    0.0, 0.0, 0.0, 0.0, 0.0, 0.068,
]


class InitialPoseSetter(Node):
    def __init__(self):
        super().__init__('go2_initial_pose')
        self.declare_parameter('x', 0.0)
        self.declare_parameter('y', 0.0)
        self.declare_parameter('z', 0.0)
        self.declare_parameter('yaw', 0.0)
        self.declare_parameter('amcl_node', 'amcl')
        self.declare_parameter('timeout', 60.0)

        self.x = float(self.get_parameter('x').value)
        self.y = float(self.get_parameter('y').value)
        self.z = float(self.get_parameter('z').value)
        self.yaw = float(self.get_parameter('yaw').value)
        self.timeout = float(self.get_parameter('timeout').value)
        amcl_node = str(self.get_parameter('amcl_node').value).lstrip('/')

        self.publisher = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
        self.client = self.create_client(GetState, f'{amcl_node}/get_state')
        self.future = None
        self.published = False
        self.deadline = time.time() + self.timeout

        self.create_timer(0.5, self.tick)
        self.get_logger().info(
            f'等待 AMCL 激活后发布初始位姿 ({self.x:.2f}, {self.y:.2f}, yaw={self.yaw:.2f})')

    def tick(self):
        if self.published:
            return

        if self.future is not None:
            if not self.future.done():
                return
            state = self.future.result().current_state.id
            self.future = None
            if state == State.PRIMARY_STATE_ACTIVE:
                self.publish()

        if time.time() > self.deadline:
            self.get_logger().warn(
                f'等待 AMCL 超时（{self.timeout:.0f} s），仍然发布一次初始位姿')
            self.publish()
            return

        if self.future is None and self.client.service_is_ready():
            self.future = self.client.call_async(GetState.Request())

    def publish(self):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = self.x
        msg.pose.pose.position.y = self.y
        msg.pose.pose.position.z = self.z
        # 只有偏航角，绕 z 轴旋转
        msg.pose.pose.orientation.z = math.sin(self.yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(self.yaw / 2.0)
        msg.pose.covariance = COVARIANCE
        self.publisher.publish(msg)
        self.published = True
        self.get_logger().info('已发布初始位姿，map→odom 变换应已建立')


def main():
    rclpy.init()
    node = InitialPoseSetter()
    try:
        while rclpy.ok() and not node.published:
            rclpy.spin_once(node, timeout_sec=0.2)
        node.destroy_node()
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
