"""独立验收工具。检查默认场地的过杆轨迹和最终落点，不向机器人发送数据。"""

import argparse
from collections import deque
from itertools import product
from math import dist
from pathlib import Path
from threading import Event
import yaml
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node


def bottom(pose, half):
    """用四元数把箱子底面四角变换到场地坐标。"""
    p, q = pose.position, pose.orientation
    x, y, z, w = q.x, q.y, q.z, q.w
    for a, b in product((-half, half), repeat=2):
        c = -half
        yield (
            p.x + (1-2*y*y-2*z*z)*a + 2*(x*y-z*w)*b + 2*(x*z+y*w)*c,
            p.y + 2*(x*y+z*w)*a + (1-2*x*x-2*z*z)*b + 2*(y*z-x*w)*c,
            p.z + 2*(x*z-y*w)*a + 2*(y*z+x*w)*b + (1-2*x*x-2*y*y)*c,
        )


class Passage:
    """只读 Gazebo 位姿。车体和每个箱子分别检查，防止只看车心而漏掉绕杆。"""

    def __init__(self, cfg):
        self.bar = cfg['bar_x']
        self.half_gap = cfg['bar_gap'] / 2
        self.half_box = cfg['box_size'] / 2
        self.previous = {}
        self.crossings = []
        self.cargo = []
        self.valid = True

    def observe(self, pose):
        name = pose.name
        robot = name == 'training_robot'
        if not robot and not name.startswith('cargo_'):
            return
        p, q = pose.position, pose.orientation
        dx = p.x - self.bar
        last = self.previous.get(name, dx)
        self.previous[name] = dx
        if (last < 0) == (dx < 0):
            return
        # 过杆平面两侧必须都有近处样本，避免把记录中断当作成功穿过。
        close = max(abs(last), abs(dx)) < 0.10
        if robot:
            # 底盘长 0.55 m，含轮宽 0.34 m。把半长与半宽投影到场地 y 轴。
            width = 0.275 * abs(2*(q.x*q.y + q.z*q.w)) + 0.17 * abs(1-2*q.x*q.x-2*q.z*q.z)
            self.valid &= close and abs(p.y) + width < self.half_gap
            self.crossings.append(dx >= 0)
        else:
            corners = list(bottom(pose, self.half_box))
            self.valid &= close and dx >= 0 and all(abs(y) < self.half_gap and z > 0.01
                                                    for _, y, z in corners)
            self.cargo.append(name)

    def passed(self, names):
        return (self.valid and self.crossings == [True, False] * 3 + [True]
                and sorted(self.cargo) == sorted(names))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--watch', action='store_true', help='在启动搬运前开始，同时检查七次过杆')
    watch = parser.parse_args().watch
    path = Path(__file__).resolve().parents[2] / 'training_sim/config/field.yaml'
    cfg = yaml.safe_load(path.read_text())
    passage = Passage(cfg)
    frames = deque(maxlen=12)
    ready = Event()
    names = [f'cargo_{i}' for i in range(4)]

    def observe(msg):
        if ready.is_set():
            return
        if watch:
            for pose in msg.pose:
                passage.observe(pose)
            if len(passage.crossings) < 7:
                return
        t = msg.header.stamp.sec + msg.header.stamp.nsec / 1e9
        if frames and t - frames[-1][0] < 0.05:
            return
        boxes = {p.name: list(bottom(p, cfg['box_size'] / 2))
                 for p in msg.pose if p.name in names}
        if len(boxes) == 4:
            # 等最后一箱也已落地，接着重新采样一段静止窗口。
            if watch and any(abs(z) >= 0.003 for box in boxes.values() for _, _, z in box):
                frames.clear()
                return
            frames.append((t, boxes))
            if len(frames) < frames.maxlen:
                return
            # 落地后的短暂滑动可能超过 1 mm，继续滚动采样直至落稳。
            if watch and any(dist(a, b) >= 0.001 for _, frame in frames for name in names
                             for a, b in zip(frame[name], boxes[name])):
                return
            ready.set()

    node = Node()
    topic = '/world/training_room/dynamic_pose/info'
    node.subscribe(Pose_V, topic, observe)
    try:
        if not ready.wait(300 if watch else 12):
            if watch:
                raise SystemExit(f'未完成全程验收，已观测到底盘过杆 {len(passage.crossings)} 次。')
            raise SystemExit('未收到足够的物资位姿，请保持仿真运行并解除暂停。')
    finally:
        node.unsubscribe(topic)
        del node

    passed = 0
    for name, label in zip(names, cfg['near_order']):
        corners = frames[-1][1][name]
        cx = cfg['zone_x']
        cy = cfg['zone_columns'][cfg['zone_order'].index(label)]
        margin = cfg['zone_size']/2 - max(max(abs(x-cx), abs(y-cy)) for x, y, _ in corners)
        movement = max(dist(a, b) for _, frame in frames for a, b in zip(frame[name], corners))
        stable = movement < 0.001 and all(abs(z) < 0.003 for _, _, z in corners)
        ok = stable and margin >= 0
        passed += int(ok)
        print(f'{label:10} {"通过" if ok else "未通过"}  底面最小边距 {margin*1000:.1f} mm'
              f'  落稳 {"是" if stable else "否"}')
    print(f'前排物资正确归位 {passed}/4')
    if watch:
        ok = passage.passed(names)
        print(f'底盘过杆 {len(passage.crossings)} 次，物资过杆 {len(passage.cargo)} 次，'
              f'通道检查{"通过" if ok else "未通过"}')
        if not ok:
            return 1
    return 0 if passed == 4 else 1


if __name__ == '__main__':
    raise SystemExit(main())

# 模块作用总结
# 独立检查箱子类别、底面四角、落地高度和静止情况。--watch 还记录底盘和物资过杆。
