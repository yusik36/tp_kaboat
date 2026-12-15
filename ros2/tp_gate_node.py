#!/usr/bin/env python3
# tp_gate_node.py  게이트 통로 인지 노드 (배선 담당. 계산은 gate_corridor.py)
#
#   python3 ros2/tp_gate_node.py [--log logs]
#
#   받는 것   라이다 점군, 전방 카메라 영상·camera_info, GPS, IMU, TF(센서 장착 자세)
#   내는 것   /tp/gate  std_msgs/Float64MultiArray, 10 Hz 고정
#               [0] seq       발행 순번 (Simulink 가 새 값인지 가늠)
#               [1] valid     1 = 아래 방위·거리를 써도 됨
#               [2] state     0 LOST, 1 OK, 2 ONE_SIDE(한쪽 부표만), 3 BLOCKED(목표 직선이 덩어리에 막힘)
#               [3] bearing   목표점 상대방위 [deg], 우현 +   (선수각 지령은 Simulink 가 만듦, C2)
#               [4] range     목표점 거리 [m]
#               [5] n_passed  인지로 센 통과 게이트 수 (게이트선을 band 안에서 넘음)
#               [6] n_ahead   앞에 보이는 게이트 수
#               [7] age       마지막 라이다 스캔 뒤 지난 시간 [s]
#             /tp/gate_debug  sensor_msgs/Image  카메라 + band·통로·목표 경로 그림 (녹화·발표용)
#               받는 쪽이 있을 때만 그림 -> 안 볼 때는 계산 부담 없음. 제어에는 안 씀
#
#   피지카 planner_node 에서 가져온 원칙
#     - 침묵하지 않음: 센서가 끊겨도 10 Hz 로 계속 내고 valid=0 으로 알림 ("변화 없음"과 "센서 다운"을 구분)
#     - 낡은 값 금지: 라이다가 0.4 s 넘게 안 오면 valid=0
#     - 통과는 "안 보여서"가 아니라 위치로: GPS 위치가 기억해 둔 게이트선을 band 안에서 넘으면 셈
#
#   피지카와 다른 점: 상태를 기억함 (그쪽은 재배치 규정 때문에 stateless 여야 했음)
#     카메라 화각 80 도라 5 m 안쪽 부표는 화면 밖 -> 멀리서 붙인 색을 월드 좌표에 기억해 둠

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
from sensor_msgs.msg import Image, CameraInfo, PointCloud2, NavSatFix, Imu
from sensor_msgs_py import point_cloud2 as pc2
from std_msgs.msg import Float64MultiArray
from cv_bridge import CvBridge
import tf2_ros

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gate_corridor as gc  # noqa: E402

BASE = 'wamv/wamv/base_link'
QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1)
STATE_CODE = {'LOST': 0, 'OK': 1, 'ONE_SIDE': 2, 'BLOCKED': 3}
R_EARTH = 6378137.0

MEM_ASSOC = 1.5     # 같은 부표로 보는 거리 [m]
MEM_FORGET = 20.0   # 이 시간 [s] 동안 다시 안 보이면 잊음
MEM_USE = 4.0       # 통로 계산에는 최근 이 시간 [s] 안에 라이다에 잡힌 부표만 씀
STALE = 0.4         # 라이다가 이보다 오래 안 오면 valid=0 [s]
IMG_MAX_AGE = 0.3   # 이보다 오래된 영상으로는 색을 붙이지 않음 [s]


def quat_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def tf_matrix(t):
    q, p = t.transform.rotation, t.transform.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    T = np.eye(4)
    T[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    T[:3, 3] = [p.x, p.y, p.z]
    return T


class Memory:
    """월드(ENU) 좌표 부표 기억. 위치는 지수평균, 색은 투표."""

    def __init__(self):
        self.b = []   # dict(e, n, red, green, seen, first)

    def update(self, cands, pose, now):
        e0, n0, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        for cd in cands:
            if cd['big']:
                continue
            e = e0 + c * cd['x'] - s * cd['y']
            n = n0 + s * cd['x'] + c * cd['y']
            best, bd = None, MEM_ASSOC
            for m in self.b:
                d = math.hypot(m['e'] - e, m['n'] - n)
                if d < bd:
                    best, bd = m, d
            if best is None:
                best = dict(e=e, n=n, red=0, green=0, seen=now, first=now, hits=0)
                self.b.append(best)
            else:
                a = 0.3
                best['e'] += a * (e - best['e'])
                best['n'] += a * (n - best['n'])
                best['seen'] = now
            best['hits'] += 1
            if cd['color'] in ('red', 'green'):
                best[cd['color']] += 1
        self.b = [m for m in self.b if now - m['seen'] < MEM_FORGET]

    def as_cands(self, pose, now, big):
        """최근에 본 부표를 선체 좌표 후보 목록으로 (색은 투표 다수결, 2 표 이상이고 반대색의 2 배 넘을 때)."""
        e0, n0, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        out = []
        for m in self.b:
            if now - m['seen'] > MEM_USE or m['hits'] < 2:
                continue
            de, dn = m['e'] - e0, m['n'] - n0
            x, y = c * de + s * dn, -s * de + c * dn
            col = 'unknown'
            if m['red'] >= 2 and m['red'] > 2 * m['green']:
                col = 'red'
            elif m['green'] >= 2 and m['green'] > 2 * m['red']:
                col = 'green'
            out.append(dict(x=x, y=y, zmax=1.0, n=m['hits'], ext=1.0, big=False, color=col))
        out += big          # 큰 덩어리(벽 등)는 이번 스캔 것만, 기억하지 않음
        out.sort(key=lambda o: math.hypot(o['x'], o['y']))
        return out


class GateLog:
    """게이트를 월드 좌표로 기억하고 배가 게이트선을 넘는지 셈."""

    def __init__(self):
        self.g = []      # dict(c, d, lat, half_w, side, passed)
        self.n_passed = 0

    def add(self, gates, pose):
        e0, n0, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        R = np.array([[c, -s], [s, c]])
        for g in gates:
            if g['virtual']:
                continue
            cw = np.array([e0, n0]) + R @ g['c']
            dw, lw = R @ g['d'], R @ g['lat']
            old = next((o for o in self.g if np.linalg.norm(o['c'] - cw) < 3.0), None)
            if old is None:
                self.g.append(dict(c=cw, d=dw, lat=lw, half_w=g['w'] / 2.0, side=None, passed=False))
            elif not old['passed']:
                old['c'] += 0.3 * (cw - old['c'])

    def step(self, pose):
        b = np.array(pose[:2])
        for o in self.g:
            s = float(np.dot(b - o['c'], o['d']))
            lat = abs(float(np.dot(b - o['c'], o['lat'])))
            if o['side'] is not None and o['side'] < 0.0 <= s and lat < o['half_w'] and not o['passed']:
                o['passed'] = True
                self.n_passed += 1
            o['side'] = s


class GateNode(Node):
    def __init__(self, a):
        super().__init__('tp_gate')
        self.a = a
        self.br = CvBridge()
        self.img = None
        self.img_t = 0.0
        self.K = None
        self.fix = None
        self.origin = None
        self.gps_off = None
        self.yaw = None
        self.T_bl = None
        self.T_bc = None
        self.mem = Memory()
        self.glog = GateLog()
        self.last = dict(state='LOST', bearing_deg=0.0, range=0.0, n_ahead=0)
        self.scan_t = 0.0
        self.seq = 0
        self.buf = tf2_ros.Buffer()
        self.tfl = tf2_ros.TransformListener(self.buf, self)
        self.create_subscription(PointCloud2, a.lidar, self.on_scan, QOS)
        self.create_subscription(Image, a.image, self.on_img, QOS)
        self.create_subscription(CameraInfo, a.info, self.on_info, QOS)
        self.create_subscription(NavSatFix, a.gps, self.on_fix, QOS)
        self.create_subscription(Imu, a.imu, self.on_imu, QOS)
        self.pub = self.create_publisher(Float64MultiArray, '/tp/gate', 10)
        self.dbg = self.create_publisher(Image, '/tp/gate_debug', 1)
        self.create_timer(0.1, self.on_timer)
        self.csv = None
        if a.log:
            os.makedirs(a.log, exist_ok=True)
            f = open(os.path.join(a.log, 'gate_node.csv'), 'w', newline='')
            self.csv = (f, csv.writer(f))
            self.csv[1].writerow(['t', 'e', 'n', 'yaw_deg', 'state', 'bearing', 'range', 'n_ahead',
                                  'n_passed', 'n_mem', 'n_red', 'n_green', 'dt_proc'])
        self.get_logger().info('tp_gate 시작: %s -> /tp/gate' % a.lidar)

    # ── 입력 ──
    def on_img(self, m):
        self.img = m
        self.img_t = time.monotonic()

    def on_info(self, m):
        self.K = np.array(m.k, float).reshape(3, 3)

    def on_fix(self, m):
        if not math.isfinite(m.latitude):
            return
        if self.origin is None:
            self.origin = (self.a.lat0, self.a.lon0)
        lat0, lon0 = self.origin
        e = math.radians(m.longitude - lon0) * R_EARTH * math.cos(math.radians(lat0))
        n = math.radians(m.latitude - lat0) * R_EARTH
        # 안테나는 base_link 에서 떨어져 있음 (11-26 실측: 선미 쪽 약 0.95 m). 보정 안 하면 배가 돌 때
        # 부표 기억이 레버암만큼 번짐. 장착 위치는 TF 에서 한 번 읽음
        if self.gps_off is None:
            try:
                T = tf_matrix(self.buf.lookup_transform(BASE, m.header.frame_id, rclpy.time.Time()))
                self.gps_off = (T[0, 3], T[1, 3])
            except Exception:
                return
        if self.yaw is None:
            return
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        ox, oy = self.gps_off
        self.fix = (e - (c * ox - s * oy), n - (s * ox + c * oy))

    def on_imu(self, m):
        self.yaw = quat_yaw(m.orientation)

    def pose(self):
        if self.fix is None or self.yaw is None:
            return None
        return (self.fix[0], self.fix[1], self.yaw)

    def frames(self, lidar_frame):
        try:
            if self.T_bl is None:
                self.T_bl = tf_matrix(self.buf.lookup_transform(BASE, lidar_frame, rclpy.time.Time()))
            if self.T_bc is None and self.img is not None:
                self.T_bc = tf_matrix(self.buf.lookup_transform(BASE, self.img.header.frame_id, rclpy.time.Time()))
        except Exception:
            pass
        return self.T_bl is not None

    # ── 계산 ──
    def on_scan(self, m):
        t0 = time.monotonic()
        pose = self.pose()
        if pose is None or not self.frames(m.header.frame_id):
            return
        rec = pc2.read_points(m, field_names=('x', 'y', 'z'), skip_nans=True)
        xyz = np.stack([rec['x'], rec['y'], rec['z']], axis=-1).astype(np.float64)
        b = gc.to_base(xyz, self.T_bl)
        cands = gc.buoy_candidates(b)
        bgr = None
        if (self.img is not None and self.K is not None and self.T_bc is not None
                and time.monotonic() - self.img_t < IMG_MAX_AGE):
            bgr = self.br.imgmsg_to_cv2(self.img, desired_encoding='bgr8')
            gc.label_colors(cands, bgr, self.K, self.T_bc)
        now = time.monotonic()
        self.mem.update(cands, pose, now)
        work = self.mem.as_cands(pose, now, [c for c in cands if c['big']])
        gates = gc.ahead(gc.pair_gates(work))
        tgt = gc.pick_target(gates, cands=work)
        self.glog.add(gates, pose)
        self.glog.step(pose)
        self.last = tgt
        self.scan_t = now
        if bgr is not None and self.dbg.get_subscription_count() > 0:
            out = self.br.cv2_to_imgmsg(gc.draw_overlay(bgr, work, gates, tgt, self.K, self.T_bc), encoding='bgr8')
            out.header = self.img.header
            self.dbg.publish(out)
        if self.csv:
            nr = sum(1 for c in work if c['color'] == 'red')
            ng = sum(1 for c in work if c['color'] == 'green')
            self.csv[1].writerow(['%.3f' % now, '%.2f' % pose[0], '%.2f' % pose[1], '%.1f' % math.degrees(pose[2]),
                                  tgt['state'], '%.2f' % tgt['bearing_deg'], '%.2f' % tgt['range'],
                                  tgt['n_ahead'], self.glog.n_passed, len(self.mem.b), nr, ng,
                                  '%.3f' % (time.monotonic() - t0)])
            self.csv[0].flush()

    def on_timer(self):
        age = time.monotonic() - self.scan_t if self.scan_t else 99.0
        t = self.last
        valid = 1.0 if (age < STALE and t['state'] in ('OK', 'ONE_SIDE')) else 0.0
        self.seq += 1
        msg = Float64MultiArray()
        msg.data = [float(self.seq), valid, float(STATE_CODE[t['state']]), float(t['bearing_deg']),
                    float(t['range']), float(self.glog.n_passed), float(t['n_ahead']), float(min(age, 99.0))]
        self.pub.publish(msg)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--lidar', default='/wamv/sensors/lidars/lidar_wamv_sensor/points')
    ap.add_argument('--image', default='/wamv/sensors/cameras/front_camera_sensor/image_raw')
    ap.add_argument('--info', default='/wamv/sensors/cameras/front_camera_sensor/camera_info')
    ap.add_argument('--gps', default='/wamv/sensors/gps/gps/fix')
    ap.add_argument('--imu', default='/wamv/sensors/imu/imu/data')
    ap.add_argument('--log', default=None, help='gate_node.csv 를 쓸 폴더')
    #  setup.m 의 lat0 lon0 (가제보 ENU 원점). 같은 원점을 써야 로그를 월드 좌표 정답과 바로 비교할 수 있음
    ap.add_argument('--lat0', type=float, default=35.1862095)
    ap.add_argument('--lon0', type=float, default=128.5665903)
    a = ap.parse_args()
    rclpy.init()
    node = GateNode(a)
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
