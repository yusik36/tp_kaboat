#!/usr/bin/env python3
# tp_scan_from_points.py  3D 점군에서 장애물 높이 띠만 골라 LaserScan 을 만듦 -> W09 회피기에 먹임
#
#   python3 ros2/tp_scan_from_points.py        (run_all.sh 가 띄움)
#
#   왜 필요한가 (2026-11-26 실측)
#     배가 내는 .../lidar_wamv_sensor/scan 은 라이다 높이(수면 위 약 1.8 m)의 수평 한 줄임.
#     장애물 구간의 차단벽 윗면 1.2 m, 돔 윗면 1.35 m 라 그 줄이 장애물 위로 지나감.
#     obs_front 자리(첫 차단벽 2 m 앞)에서 440 칸 중 16 칸만 잡힘 -> W09 회피기가 사실상 장님
#   하는 일
#     점군에서 선체 기준 높이 z_min~z_max 의 점만 남기고 (물결 반사 고리는 0.47 m 아래, 게이트 인지 때 실측)
#     자기 배 상자를 빼고, 각도 칸마다 가장 가까운 수평거리를 뽑아 원래 scan 과 같은 꼴로 냄
#   내는 것: /tp/scan  sensor_msgs/LaserScan  (프레임·각도 칸은 원래 scan 과 같게: −180~180°, 440 칸)
#
#   인지 전처리일 뿐 판단·제어는 없음 (C2). 회피 판단은 W09 vfh_avoider, 제어는 Simulink

import argparse
import math
import os
import sys

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import PointCloud2, LaserScan
from sensor_msgs_py import point_cloud2 as pc2
import tf2_ros

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from tp_gate_node import tf_matrix, BASE  # noqa: E402

QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1)


class ScanFromPoints(Node):
    def __init__(self, a):
        super().__init__('tp_scan_from_points')
        self.a = a
        self.T = None
        self.buf = tf2_ros.Buffer()
        self.tfl = tf2_ros.TransformListener(self.buf, self)
        self.pub = self.create_publisher(LaserScan, a.out, QOS)
        self.create_subscription(PointCloud2, a.points, self.on_pc, QOS)
        self.n = a.bins
        self.get_logger().info('%s -> %s (선체 기준 z %.2f~%.2f m)' % (a.points, a.out, a.z_min, a.z_max))

    def on_pc(self, m):
        if self.T is None:
            try:
                self.T = tf_matrix(self.buf.lookup_transform(BASE, m.header.frame_id, rclpy.time.Time()))
            except Exception:
                return
        rec = pc2.read_points(m, field_names=('x', 'y', 'z'), skip_nans=True)
        xyz = np.stack([rec['x'], rec['y'], rec['z']], axis=-1).astype(np.float64)
        xyz = xyz[np.isfinite(xyz).all(axis=1)]
        b = xyz @ self.T[:3, :3].T + self.T[:3, 3]          # 선체 좌표 (높이 판정용)
        keep = ((b[:, 2] > self.a.z_min) & (b[:, 2] < self.a.z_max)
                & ~((np.abs(b[:, 0]) < self.a.self_x) & (np.abs(b[:, 1]) < self.a.self_y)))
        p = xyz[keep]                                        # 라이다 좌표 (거리·각도는 라이다 원점 기준)
        rng = np.hypot(p[:, 0], p[:, 1])
        ang = np.arctan2(p[:, 1], p[:, 0])
        inc = 2.0 * math.pi / self.n
        idx = np.clip(((ang + math.pi) / inc).astype(int), 0, self.n - 1)
        ranges = np.full(self.n, np.inf)
        np.minimum.at(ranges, idx, rng)
        s = LaserScan()
        s.header = m.header
        s.angle_min = -math.pi
        s.angle_max = math.pi - inc
        s.angle_increment = inc
        s.time_increment = 0.0
        s.scan_time = 0.1
        s.range_min = 0.1
        s.range_max = 40.0
        s.ranges = [float(r) for r in ranges]
        self.pub.publish(s)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--points', default='/wamv/sensors/lidars/lidar_wamv_sensor/points')
    ap.add_argument('--out', default='/tp/scan')
    ap.add_argument('--z-min', dest='z_min', type=float, default=0.5)
    ap.add_argument('--z-max', dest='z_max', type=float, default=3.0)
    ap.add_argument('--self-x', dest='self_x', type=float, default=3.5)
    ap.add_argument('--self-y', dest='self_y', type=float, default=2.0)
    ap.add_argument('--bins', type=int, default=440)
    a = ap.parse_args()
    rclpy.init()
    node = ScanFromPoints(a)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
