#!/usr/bin/python3
"""台阶盲爬脚本：以固定速度直行，靠 CHAMP 固定步态爬过台阶。

不做地图规划（2D 地图表达不了台阶高度），只发 /cmd_vel 并靠真值判断是否走完。

用法（仿真已启动、机器人站在台阶前）：
    ros2 run go2_navigation climb_stairs.py
    ros2 run go2_navigation climb_stairs.py --ros-args -p speed:=0.08 -p target_x:=2.0

修正记录（2026-12-08）：
    旧版本只在「停车」时发布 /cmd_vel，tick 里从来没发过速度指令，
    所以机器人全程几乎不动（实测只漂了 0.42 m），测试结果无意义。
    现在每个周期都发布速度，并统计发布次数用于区分「没发指令」和「发了但车不动」。

判定依据（结束时打印）：
    * 最高 z：单级 0.10 m 台阶应从 0.21 升到 ~0.31；三级台阶应到 ~0.51
    * 最低 z：<0.12 说明摔倒
    * 最终 x：越过台阶才算完成
"""

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node


class ClimbStairs(Node):
    def __init__(self):
        super().__init__('climb_stairs')
        self.declare_parameter('speed', 0.10)
        self.declare_parameter('target_x', 4.0)
        self.declare_parameter('timeout', 180.0)
        self.declare_parameter('startup_timeout', 60.0)
        self.declare_parameter('rate', 10.0)

        self.speed = float(self.get_parameter('speed').value)
        self.target_x = float(self.get_parameter('target_x').value)
        self.timeout = float(self.get_parameter('timeout').value)
        self.startup_timeout = float(self.get_parameter('startup_timeout').value)

        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        # 只用真值：/odom 的 pose 字段在本项目里有已知数值 bug（详见里程碑），
        # 拿它当位置会导致“起点就是 8.38 m、立刻判定已到达”这种荒谬结果。
        self.create_subscription(Odometry, '/odom/ground_truth', lambda m: self.on_odom(m, 'truth'), 10)

        self.created_at = self.get_clock().now()
        self.start_time = None
        self.last_log = 0.0
        self.source = None
        self.pose = None
        self.start_pose = None
        self.max_z = -1e9
        self.min_z = 1e9
        self.cmd_count = 0
        self.done = False

        self.create_timer(1.0 / float(self.get_parameter('rate').value), self.tick)
        self.get_logger().info(
            f'等待里程计（最多 {self.startup_timeout:.0f}s），'
            f'之后以 {self.speed} m/s 前进到 x>={self.target_x}')

    def on_odom(self, msg, source):
        p = msg.pose.pose.position
        self.pose = (p.x, p.y, p.z)
        self.source = source

    def elapsed(self):
        if self.start_time is None:
            return 0.0
        return (self.get_clock().now() - self.start_time).nanoseconds / 1e9

    def since_created(self):
        return (self.get_clock().now() - self.created_at).nanoseconds / 1e9

    def finish(self, reason):
        self.done = True
        for _ in range(20):
            self.pub.publish(Twist())
        if self.pose is None:
            self.get_logger().error(
                f'结束（{reason}）：从未收到里程计，发出 /cmd_vel {self.cmd_count} 次')
        else:
            x, y, z = self.pose
            self.get_logger().info(
                f'结束（{reason}）：最终 x={x:.2f} y={y:.2f} z={z:.2f}，'
                f'过程中最高 z={self.max_z:.3f} 最低 z={self.min_z:.3f}，'
                f'发出 /cmd_vel {self.cmd_count} 次，运行 {self.elapsed():.1f}s，'
                f'数据源={self.source}')
        raise SystemExit(0)

    def tick(self):
        if self.done:
            return

        if self.pose is None:
            if self.since_created() > self.startup_timeout:
                self.get_logger().error(f'{self.startup_timeout:.0f}s 内没收到里程计，放弃')
                self.finish('等不到里程计')
            return

        if self.start_time is None:
            self.start_time = self.get_clock().now()
            self.start_pose = self.pose
            self.get_logger().info(
                f'开始前进：起点 ({self.pose[0]:.2f}, {self.pose[1]:.2f}, {self.pose[2]:.2f})，'
                f'数据源={self.source}')

        x, y, z = self.pose
        self.max_z = max(self.max_z, z)
        self.min_z = min(self.min_z, z)
        t = self.elapsed()

        if t - self.last_log >= 2.0:
            self.last_log = t
            moved = abs(x - self.start_pose[0])
            self.get_logger().info(
                f't={t:5.1f}s  x={x:6.2f}  y={y:5.2f}  z={z:5.2f}  '
                f'行进={moved:5.2f}m  cmd={self.cmd_count}')
            if t > 5.0 and moved < 0.02:
                self.get_logger().warn('已发速度 5 秒但位移 < 2 cm，可能没真的走起来')

        if x >= self.target_x:
            self.finish('已越过台阶')
        elif t >= self.timeout:
            self.finish('超时')

        twist = Twist()
        twist.linear.x = self.speed
        self.pub.publish(twist)
        self.cmd_count += 1


def main():
    rclpy.init()
    node = ClimbStairs()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
