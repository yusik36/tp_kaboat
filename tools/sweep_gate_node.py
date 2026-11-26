#!/usr/bin/env python3
# sweep_gate_node.py  tp_gate_node 를 Simulink 없이 검증: 배를 게이트 정답 경로를 따라 1 m 씩 순간이동시키며 /tp/gate 를 기록
#
#   bash run_all.sh (GUI)  ->  python3 ros2/tp_gate_node.py --log logs  ->  python3 tools/sweep_gate_node.py
#
#   검사
#     V  valid 비율 >= 0.9 (출발 직후 색을 모으는 1~2 걸음은 빼고 셈)
#     T  valid 일 때 목표점(배 + 거리·방위)이 정답 중심선 꺾은선에서 2.0 m 안 (band 반폭 ~2.0 m)
#     P  끝났을 때 n_passed == 6
#
#   순간이동이라 실제 주행보다 쉬운 시험임 (흔들림·지연 없음). 실주행 검증은 Simulink 연결 뒤 가제보에서

import math
import os
import subprocess
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from grab_gate_frames import GOTO  # noqa: E402

GX = [0.0, 2.6, 2.6, 0.0, -2.6, -2.6]
GY = [-26.0, -20.5, -15.0, -9.5, -4.0, 1.5]
PATH = np.array([[0.0, -32.0]] + list(zip(GX, GY)) + [[-2.6, 6.5]])


def dist_to_path(p):
    best = 1e9
    for a, b in zip(PATH[:-1], PATH[1:]):
        s = np.clip(np.dot(p - a, b - a) / np.dot(b - a, b - a), 0, 1)
        best = min(best, float(np.linalg.norm(a + s * (b - a) - p)))
    return best


class Rx(Node):
    def __init__(self):
        super().__init__('tp_sweep_gate')
        self.msg = None
        self.create_subscription(Float64MultiArray, '/tp/gate', lambda m: setattr(self, 'msg', m), 10)

    def fresh(self, after_seq, timeout=3.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.msg is not None and self.msg.data[0] > after_seq:
                return list(self.msg.data)
        return None


def main():
    rclpy.init()
    rx = Rx()
    pts = []
    for a, b in zip(PATH[:-1], PATH[1:]):
        n = max(int(np.linalg.norm(b - a) / 1.0), 1)
        for k in range(n):
            pts.append((a + (b - a) * k / n, math.atan2(b[1] - a[1], b[0] - a[0])))
    rows = []
    seq = 0
    for i, (p, yaw) in enumerate(pts):
        subprocess.run(['bash', GOTO, '--', '%.2f' % p[0], '%.2f' % p[1], '%.1f' % math.degrees(yaw)],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        time.sleep(0.6)                       # 라이다 6 스캔 정도
        d = rx.fresh(seq)
        if d is None:
            print('%3d  /tp/gate 안 옴' % i)
            continue
        seq = d[0]
        valid, state, brg, rng, npass = d[1], int(d[2]), d[3], d[4], int(d[5])
        err = float('nan')
        if valid:
            th = yaw - math.radians(brg)
            tgt = p + rng * np.array([math.cos(th), math.sin(th)])
            err = dist_to_path(tgt)
        rows.append((i, valid, state, brg, rng, npass, err))
        print('%3d (%5.1f,%6.1f) yaw %5.1f | valid %d state %d brg %+6.1f R %5.1f passed %d | 목표-중심선 %.2f m'
              % (i, p[0], p[1], math.degrees(yaw), valid, state, brg, rng, npass, err))
    rx.destroy_node()
    rclpy.shutdown()
    r = rows[2:]
    vr = np.mean([x[1] for x in r]) if r else 0
    #   T 는 6 번 게이트선 전까지만: 그 뒤는 GateRun 이 끝나 HoldWP1 로 넘어가는 구간이라 앞 부표(도크 등)를 보는 게 정상
    errs = [x[6] for x, (p, _) in zip(rows, pts) if x[1] and p[1] < GY[-1] and x[0] >= 2]
    emax = max(errs) if errs else float('nan')
    npass = rows[-1][5] if rows else 0
    bad = [(x[0], round(x[6], 2)) for x, (p, _) in zip(rows, pts) if x[1] and p[1] < GY[-1] and x[6] > 1.0]
    print('\n목표-중심선 1 m 넘은 걸음:', bad)
    print('V valid 비율 %.2f %s | T 목표-중심선 최대 %.2f m %s | P 통과 %d/6 %s'
          % (vr, 'o' if vr >= 0.9 else 'X', emax, 'o' if emax <= 2.0 else 'X', npass, 'o' if npass == 6 else 'X'))


if __name__ == '__main__':
    main()
