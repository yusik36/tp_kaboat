#!/usr/bin/env python3
# grab_gate_frames.py  게이트 앞 자리마다 카메라 한 장 + 라이다 한 스캔 + 센서 장착 자세를 저장
#
#   bash run_all.sh 로 가제보를 GUI 로 띄운 뒤 (headless 는 라이다가 안 나옴)
#   python3 tools/grab_gate_frames.py                  # 기본 자리 전부
#   python3 tools/grab_gate_frames.py --only gate1 g12  # 일부만
#
#   저장: data/gate_frames/<이름>.npz
#     img (H,W,3 BGR), K (3x3), cam_frame, T_base_cam (4x4)
#     xyz (N,3, 라이다 좌표계), lidar_frame, T_base_lidar (4x4)
#     truth_enu (동, 북, 선수각deg) : goto 로 옮긴 자리 (가라앉힌 뒤 약간 밀릴 수 있음)
#
#   오프라인 검증(tools/test_gate_corridor.py)이 이 파일만 읽음. 가제보 없이 인지 로직을 고칠 수 있게 하려는 것
#   (피지카 physicar_planner 의 corridor.py + YS_corridor_test.py 방식)
#
#   순간이동은 인지 확인용임. 채점 주행에서는 쓰지 않음 (경기규정 6.2(2))

import argparse
import math
import os
import subprocess
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image, CameraInfo, PointCloud2
from sensor_msgs_py import point_cloud2 as pc2
from cv_bridge import CvBridge
import tf2_ros

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
CAP = None
for d in (os.environ.get('CAPSTONE_DIR', ''), os.path.expanduser('~/Capstone-Design'),
          os.path.expanduser('~/capstone_ws/Capstone-Design')):
    if d and os.path.isdir(os.path.join(d, '1_2026-2학기_강의자료/60-텀프로젝트')):
        CAP = d
        break
GOTO = os.path.join(CAP, '1_2026-2학기_강의자료/60-텀프로젝트/TP_haeyang/goto.sh') if CAP else None

CAM_IMAGE = '/wamv/sensors/cameras/front_camera_sensor/image_raw'
CAM_INFO = '/wamv/sensors/cameras/front_camera_sensor/camera_info'
LIDAR_POINTS = '/wamv/sensors/lidars/lidar_wamv_sensor/points'
BASE = 'wamv/wamv/base_link'
QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1)

#  이름: (동, 북, 선수각deg)  ENU. 게이트 중심 동 0, 2.6, 2.6, 0, -2.6, -2.6 / 북 -26, -20.5, -15, -9.5, -4, 1.5
SPOTS = {
    'start':   (0.0, -32.0, 90),    # 출발선. 1 번 게이트 6 m 앞
    'gate1':   (0.0, -34.0, 90),    # 1 번 8 m 앞
    'far':     (0.0, -42.0, 90),    # 1 번 16 m 앞. 게이트 여러 쌍이 겹쳐 보이는 자리
    'g12':     (1.3, -23.2, 75),    # 1·2 번 사이, 동쪽으로 비스듬히 (S 자 첫 굽이)
    'gate3':   (2.6, -23.0, 90),    # 3 번 8 m 앞
    'g34':     (1.3, -12.2, 105),   # 3·4 번 사이, 서쪽으로 비스듬히
    'gate6':   (-2.6, -4.5, 90),    # 6 번 6 m 앞
    'off_e':   (3.5, -33.0, 90),    # 출발 직후 동쪽으로 밀린 자리 (1 번 빨강 쪽으로 치우침)
    'yaw_w':   (0.0, -33.0, 120),   # 선수가 서쪽으로 30 도 틀어진 자리 (한쪽 부표만 보일 수 있음)
}
#  탐색 부표 (빨강 (-31, 28), 초록 (-57, 23), 노랑 (-42, 7)). --set search 로 data/search_frames/ 에 저장
SEARCH_SPOTS = {
    's_red':   (-31.0, 20.0, 90),    # 빨강 정면 8 m (goto search_red)
    's_grn':   (-57.0, 15.0, 90),    # 초록 정면 8 m
    's_ylw':   (-42.0, -1.0, 90),    # 노랑 정면 8 m
    's_dock':  (-16.0, 19.0, 170),   # 도크에서 빠져나와 서쪽을 봄. 빨강 15 m, 초록 41 m
    's_red2g': (-36.0, 27.0, 190),   # 빨강을 돌고 초록 쪽을 봄 (21 m)
    's_g2y':   (-53.0, 20.0, -40),   # 초록을 돌고 노랑 쪽을 봄 (17 m)
}
#  도킹 표식 (2d, 11-30). 판은 동 -8.6 / 0 / +8.6, 북 29.38, 높이 3.0 m. --set dock -> data/dock_frames/
DOCK_SPOTS = {
    'd_look':   (0.0, 17.0, 90),     # 관측점 (setup.m enu.dock_look), 판까지 12.4 m
    'd_look_w': (-2.5, 17.0, 90),    # 관측점에서 서쪽으로 밀림
    'd_look_e': (2.5, 17.0, 90),     # 동쪽으로 밀림
    'd_yaw_l':  (0.0, 17.0, 105),    # 선수가 서쪽으로 15 도
    'd_yaw_r':  (0.0, 17.0, 75),     # 동쪽으로 15 도
    'd_far':    (0.0, 12.0, 90),     # 17.4 m (WP1 근처)
    'd_wp1':    (-3.0, 10.0, 90),    # WP1 유지점 (setup.m G.wp1), 19.6 m
    'd_near':   (0.0, 19.5, 90),     # 9.9 m, 옆 판이 화각 끝에 걸림
    'd_obl_w':  (-6.0, 15.0, 70),    # 서쪽에서 비스듬히
    'd_obl_e':  (6.0, 15.0, 110),    # 동쪽에서 비스듬히
}
#  옆걸음 선회 중 자세 (2c, 11-30): 반경 5 m 원 위 네 곳에서 부표 중심을 바라봄. 배경(도크 표식, 다른 부표)이 바뀌는 걸 봄
for _nm, (_bx, _by) in (('red', (-31.0, 28.0)), ('grn', (-57.0, 23.0)), ('ylw', (-42.0, 7.0))):
    for _a in (0, 90, 180, 270):
        _r = math.radians(_a)
        SEARCH_SPOTS['o_%s_%03d' % (_nm, _a)] = (round(_bx + 5.0 * math.cos(_r), 2),
                                                 round(_by + 5.0 * math.sin(_r), 2), (_a + 180) % 360)


def T_from_tf(t):
    q = t.transform.rotation
    p = t.transform.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = [p.x, p.y, p.z]
    return T


class Grab(Node):
    def __init__(self):
        super().__init__('tp_grab_gate_frames')
        self.msgs = {}
        self.create_subscription(Image, CAM_IMAGE, lambda m: self._put('img', m), QOS)
        self.create_subscription(CameraInfo, CAM_INFO, lambda m: self._put('info', m), QOS)
        self.create_subscription(PointCloud2, LIDAR_POINTS, lambda m: self._put('pc', m), QOS)
        self.buf = tf2_ros.Buffer()
        self.tfl = tf2_ros.TransformListener(self.buf, self)

    def _put(self, k, m):
        self.msgs[k] = (time.monotonic(), m)

    def fresh(self, after, timeout=15.0):
        """after 이후에 들어온 세 토픽을 모두 받을 때까지 돈다."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            if all(k in self.msgs and self.msgs[k][0] > after for k in ('img', 'info', 'pc')):
                return {k: self.msgs[k][1] for k in ('img', 'info', 'pc')}
        missing = [k for k in ('img', 'info', 'pc') if k not in self.msgs or self.msgs[k][0] <= after]
        raise TimeoutError('못 받음: %s (가제보 GUI 모드인지, ROS_DOMAIN_ID=7 인지)' % missing)

    def tf(self, frame, timeout=5.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            try:
                return T_from_tf(self.buf.lookup_transform(BASE, frame, rclpy.time.Time()))
            except Exception:
                pass
        raise TimeoutError('TF %s -> %s 없음' % (BASE, frame))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--only', nargs='*', default=None)
    ap.add_argument('--set', choices=('gate', 'search', 'dock'), default='gate',
                    help='gate: 게이트 자리 -> data/gate_frames, search: 탐색 부표 자리 -> data/search_frames')
    ap.add_argument('--out', default=None)
    ap.add_argument('--settle', type=float, default=3.0, help='옮긴 뒤 가라앉히는 시간 [s]')
    a = ap.parse_args()
    if not GOTO:
        sys.exit('강의 저장소를 못 찾음 (CAPSTONE_DIR)')
    spots = {'gate': SPOTS, 'search': SEARCH_SPOTS, 'dock': DOCK_SPOTS}[a.set]
    if a.out is None:
        a.out = os.path.join(ROOT, 'data', a.set + '_frames')
    os.makedirs(a.out, exist_ok=True)

    rclpy.init()
    node = Grab()
    names = a.only or list(spots)
    for name in names:
        e, n, yaw = spots[name]
        subprocess.run(['bash', GOTO, '--', str(e), str(n), str(yaw)],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False)
        time.sleep(a.settle)
        m = node.fresh(time.monotonic())
        bgr = CvBridge().imgmsg_to_cv2(m['img'], desired_encoding='bgr8')
        K = np.array(m['info'].k, float).reshape(3, 3)
        rec = pc2.read_points(m['pc'], field_names=('x', 'y', 'z'), skip_nans=True)
        xyz = np.stack([rec['x'], rec['y'], rec['z']], axis=-1).astype(np.float64)
        cam_frame = m['info'].header.frame_id or m['img'].header.frame_id
        lid_frame = m['pc'].header.frame_id
        T_bc = node.tf(cam_frame)
        T_bl = node.tf(lid_frame)
        path = os.path.join(a.out, name + '.npz')
        np.savez_compressed(path, img=bgr, K=K, cam_frame=cam_frame, T_base_cam=T_bc,
                            xyz=xyz, lidar_frame=lid_frame, T_base_lidar=T_bl,
                            truth_enu=np.array([e, n, yaw], float))
        print('%-7s  img %dx%d  점 %5d  cam=%s  lidar=%s  -> %s'
              % (name, bgr.shape[1], bgr.shape[0], len(xyz), cam_frame, lid_frame, path))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
