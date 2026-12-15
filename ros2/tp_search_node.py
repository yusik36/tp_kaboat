#!/usr/bin/env python3
# tp_search_node.py  탐색 부표 인지 노드 (배선 담당. 계산은 search_buoy.py)
#
#   python3 ros2/tp_search_node.py [--log logs]
#
#   받는 것   라이다 점군, 전방 카메라 영상·camera_info, TF(센서 장착 자세)
#   내는 것   /tp/buoys  std_msgs/Float64MultiArray, 10 Hz 고정
#               [0] seq     발행 순번
#               [1] age     마지막 라이다 스캔 뒤 지난 시간 [s]
#               [2 + 4i ...] 색 i (0 빨강, 1 초록, 2 노랑) 마다  valid, bearing_deg(우현 +), range [m], area [px]
#             /tp/buoys_debug  sensor_msgs/Image  카메라 + 잡은 부표 상자·거리·방위 (녹화·발표용, 받는 쪽이 있을 때만)
#             방위·거리만 냄. 선회 중심 추정·선수각·속도 지령은 Simulink BuoyIn·tp_guidance (C2)
#
#   tp_gate_node.py 의 원칙을 그대로 따름: 침묵하지 않음(끊겨도 valid=0 으로 10 Hz), 낡은 값 금지(0.4 s)

import argparse
import csv
import math
import os
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image, CameraInfo, PointCloud2
from sensor_msgs_py import point_cloud2 as pc2
from std_msgs.msg import Float64MultiArray
from cv_bridge import CvBridge
import tf2_ros

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import search_buoy as sb  # noqa: E402
from tp_gate_node import tf_matrix, BASE, QOS  # noqa: E402

STALE = 0.4
IMG_MAX_AGE = 0.3


class SearchNode(Node):
    def __init__(self, a):
        super().__init__('tp_search')
        self.br = CvBridge()
        self.img = None
        self.img_t = 0.0
        self.K = None
        self.T_bl = None
        self.T_bc = None
        self.res = {c: None for c in sb.ORDER}
        self.scan_t = 0.0
        self.seq = 0
        self.buf = tf2_ros.Buffer()
        self.tfl = tf2_ros.TransformListener(self.buf, self)
        self.create_subscription(PointCloud2, a.lidar, self.on_scan, QOS)
        self.create_subscription(Image, a.image, self.on_img, QOS)
        self.create_subscription(CameraInfo, a.info, self.on_info, QOS)
        self.pub = self.create_publisher(Float64MultiArray, '/tp/buoys', 10)
        self.dbg = self.create_publisher(Image, '/tp/buoys_debug', 1)
        self.create_timer(0.1, self.on_timer)
        self.csv = None
        if a.log:
            os.makedirs(a.log, exist_ok=True)
            f = open(os.path.join(a.log, 'search_node.csv'), 'w', newline='')
            self.csv = (f, csv.writer(f))
            hdr = ['t']
            for c in sb.ORDER:
                hdr += [c + '_brg', c + '_rng', c + '_rad', c + '_area']
            self.csv[1].writerow(hdr + ['dt_proc'])
        self.get_logger().info('tp_search 시작: %s -> /tp/buoys' % a.lidar)

    def on_img(self, m):
        self.img = m
        self.img_t = time.monotonic()

    def on_info(self, m):
        self.K = np.array(m.k, float).reshape(3, 3)

    def frames(self, lidar_frame):
        try:
            if self.T_bl is None:
                self.T_bl = tf_matrix(self.buf.lookup_transform(BASE, lidar_frame, rclpy.time.Time()))
            if self.T_bc is None and self.img is not None:
                self.T_bc = tf_matrix(self.buf.lookup_transform(BASE, self.img.header.frame_id, rclpy.time.Time()))
        except Exception:
            pass
        return self.T_bl is not None and self.T_bc is not None

    def on_scan(self, m):
        t0 = time.monotonic()
        if self.img is None or self.K is None or not self.frames(m.header.frame_id):
            return
        if time.monotonic() - self.img_t > IMG_MAX_AGE:
            self.res = {c: None for c in sb.ORDER}
            self.scan_t = time.monotonic()
            return
        rec = pc2.read_points(m, field_names=('x', 'y', 'z'), skip_nans=True)
        xyz = np.stack([rec['x'], rec['y'], rec['z']], axis=-1).astype(np.float64)
        xyz = xyz[np.isfinite(xyz).all(axis=1)]          # 최대 거리 밖은 inf 로 옴
        b = (self.T_bl[:3, :3] @ xyz.T).T + self.T_bl[:3, 3]
        bgr = self.br.imgmsg_to_cv2(self.img, desired_encoding='bgr8')
        self.res = sb.detect(b, bgr, self.K, self.T_bc)
        self.scan_t = time.monotonic()
        if self.dbg.get_subscription_count() > 0:
            out = self.br.cv2_to_imgmsg(sb.draw_overlay(bgr, self.res), encoding='bgr8')
            out.header = self.img.header
            self.dbg.publish(out)
        if self.csv:
            row = ['%.3f' % self.scan_t]
            for c in sb.ORDER:
                r = self.res[c]
                row += (['%.2f' % r['bearing_deg'], '%.2f' % r['range'], '%.2f' % r['rad'], r['area']]
                        if r else ['', '', '', ''])
            self.csv[1].writerow(row + ['%.3f' % (time.monotonic() - t0)])
            self.csv[0].flush()

    def on_timer(self):
        age = time.monotonic() - self.scan_t if self.scan_t else 99.0
        self.seq += 1
        d = [float(self.seq), float(min(age, 99.0))]
        for c in sb.ORDER:
            r = self.res[c]
            if r is not None and age < STALE:
                d += [1.0, float(r['bearing_deg']), float(r['range']), float(r['area'])]
            else:
                d += [0.0, 0.0, 0.0, 0.0]
        msg = Float64MultiArray()
        msg.data = d
        self.pub.publish(msg)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--lidar', default='/wamv/sensors/lidars/lidar_wamv_sensor/points')
    ap.add_argument('--image', default='/wamv/sensors/cameras/front_camera_sensor/image_raw')
    ap.add_argument('--info', default='/wamv/sensors/cameras/front_camera_sensor/camera_info')
    ap.add_argument('--log', default=None, help='search_node.csv 를 쓸 폴더')
    a = ap.parse_args()
    rclpy.init()
    node = SearchNode(a)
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
