#!/usr/bin/env python3
# test_search_buoy.py  저장한 탐색 프레임(data/search_frames)으로 search_buoy.detect 를 검증 (가제보 없이)
#
#   python3 tools/test_search_buoy.py [--png out_dir]
#
#   자리마다 세 색을 찾고, 찾은 방위·거리를 goto 자세(truth_enu)로 월드 좌표로 바꿔 알려진 부표 좌표와 비교함
#   합격: 그 자리에서 "봐야 하는" 부표(이름 속 색, 선회 자세는 정면 부표)가 0.8 m 안으로 잡힘
#         다른 색 관측은 정보로만 출력 (BuoyIn 이 알려진 좌표 6 m 안만 받으므로 멀리 있는 것은 걸러짐)

import argparse
import glob
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), 'ros2'))
import search_buoy as sb  # noqa: E402

BUOY = {'red': (-31.0, 28.0), 'green': (-57.0, 23.0), 'yellow': (-42.0, 7.0)}   # ENU (setup.m enu.buoy)
WANT = {'s_red': 'red', 's_grn': 'green', 's_ylw': 'yellow', 's_dock': 'red', 's_red2g': 'green', 's_g2y': 'yellow'}
TOL = 0.8


def want_of(name):
    if name in WANT:
        return WANT[name]
    for k, c in (('red', 'red'), ('grn', 'green'), ('ylw', 'yellow')):
        if name.startswith('o_' + k):
            return c
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dir', default=os.path.join(os.path.dirname(HERE), 'data', 'search_frames'))
    ap.add_argument('--png', default=None)
    a = ap.parse_args()
    files = sorted(glob.glob(os.path.join(a.dir, '*.npz')))
    if not files:
        sys.exit('프레임 없음: python3 tools/grab_gate_frames.py --set search')
    ok = 0
    for f in files:
        name = os.path.splitext(os.path.basename(f))[0]
        z = np.load(f, allow_pickle=True)
        xyz = z['xyz']
        xyz = xyz[np.isfinite(xyz).all(axis=1)]
        T = z['T_base_lidar']
        b = (T[:3, :3] @ xyz.T).T + T[:3, 3]
        res = sb.detect(b, z['img'], z['K'], z['T_base_cam'])
        e0, n0, yaw = z['truth_enu']
        c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        want = want_of(name)
        parts = []
        passed = False
        for col in sb.ORDER:
            r = res[col]
            if r is None:
                parts.append('%s -' % col[0])
                continue
            x, y = r['range'] * math.cos(math.radians(r['bearing_deg'])), -r['range'] * math.sin(math.radians(r['bearing_deg']))
            e, n = e0 + c * x - s * y, n0 + s * x + c * y
            err = math.hypot(e - BUOY[col][0], n - BUOY[col][1])
            parts.append('%s %+5.1f° %5.1fm err %4.1f (r%.2f a%d)' % (col[0], r['bearing_deg'], r['range'], err,
                                                                     r['rad'], r['area']))
            if col == want and err < TOL:
                passed = True
        ok += passed
        print('%-10s %-6s %s  %s' % (name, want, 'PASS' if passed else 'FAIL', ' | '.join(parts)))
        if a.png:
            import cv2
            os.makedirs(a.png, exist_ok=True)
            img = z['img'].copy()
            bgr = {'red': (40, 40, 230), 'green': (60, 200, 60), 'yellow': (40, 220, 230)}
            for col in sb.ORDER:
                r = res[col]
                if r:
                    u0, u1, v0, v1 = r['blob'][:4]
                    cv2.rectangle(img, (u0, v0), (u1, v1), bgr[col], 2)
                    cv2.putText(img, '%.1fm' % r['range'], (u0, max(v0 - 4, 10)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, bgr[col], 1)
            cv2.imwrite(os.path.join(a.png, name + '.png'), img)
    print('\n합격 %d / %d' % (ok, len(files)))
    return 0 if ok == len(files) else 1


if __name__ == '__main__':
    sys.exit(main())
