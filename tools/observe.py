"""A2/A6 只读观察。指令年龄来自仿真时间，刷新与数据中断检测使用墙钟。"""
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class Monitor(Node):
    def __init__(self):
        super().__init__('training_observer')
        self.latest = {}
        drive = '/diff_drive_controller/'
        for key, kind, topic in [('clock', Clock, '/clock'), ('cmd', TwistStamped, drive+'cmd_vel'),
                                 ('out', TwistStamped, drive+'cmd_vel_out'),
                                 ('odom', Odometry, drive+'odom'), ('joint', JointState, '/joint_states'),
                                 ('seal', Bool, '/suction/sealed')]:
            qos = (QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
                   if key == 'seal' else qos_profile_sensor_data)
            self.create_subscription(kind, topic, lambda msg, k=key: self.record(k, msg), qos)
        self.create_timer(0.20, self.report)

    def record(self, key, msg):
        self.latest[key] = (time.monotonic(), msg)

    def read(self, key):
        stamp, msg = self.latest.get(key, (0, None))
        # cmd 显示最后一条及年龄。密封话题仅在状态改变时发布。
        if key not in ('cmd', 'seal') and time.monotonic() - stamp > 0.6:
            return None
        return msg

    def report(self):
        def pair(twist):
            return f'{twist.linear.x:+.2f}/{twist.angular.z:+.2f}' if twist else '—'

        clock, cmd, out, odom, joints, seal = (self.read(k) for k in
                                             ('clock', 'cmd', 'out', 'odom', 'joint', 'seal'))
        now = seconds(clock.clock) if clock else None
        age = f'{now-seconds(cmd.header.stamp):.2f}s' if cmd and clock else '—'
        wheels = arm = '—'
        if joints:
            vel = dict(zip(joints.name, joints.velocity))
            pos = dict(zip(joints.name, joints.position))
            wheels = '/'.join(f'{vel[k]:+.1f}' if k in vel else '—' for k in
                              ('front_left_wheel_joint', 'front_right_wheel_joint'))
            arm = '/'.join(f'{pos[k]:.2f}' if k in pos else '—'
                           for k in (f'arm_{i}_joint' for i in range(1, 5)))
        print(f't={now:.2f}' if clock else '时钟缺失或中断',
              '末指令', pair(cmd.twist if cmd else None), '年龄', age,
              '限速后', pair(out.twist if out else None), '里程计', pair(odom.twist.twist if odom else None),
              '前轮', wheels, '臂', arm, '最近密封', seal.data if seal else '—')


if __name__ == '__main__':
    rclpy.init()
    monitor = Monitor()
    print('只读 | 速度为线速度 m/s 和角速度 rad/s，前轮为左/右 rad/s，臂为关节 1～4 rad。— 表示无数据。')
    try:
        rclpy.spin(monitor)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        monitor.destroy_node()
        rclpy.try_shutdown()
