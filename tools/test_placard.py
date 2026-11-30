#!/usr/bin/env python3
# test_placard.py  저장한 도킹 프레임(data/dock_frames)으로 placard.detect 를 검증 (가제보 없이)
#
#   python3 tools/test_placard.py [--png out_dir]
#
#   1) 실제 프레임: 찾은 표식마다 방위를 goto 자세로 월드 동 좌표로 바꿔(판 북 29.38 선과 만나는 점)
#      가장 가까운 베이의 정답(서 파랑 네모 · 가운데 초록 원형 · 동 빨강 삼각형)과 색·모양을 맞춰 봄
#      합격: 오분류 0, 그 자리에서 온전히 보여야 하는 판(화면 가장자리에 안 잘린 판)을 모두 찾음
#   2) 합성: 실제 프레임의 기호 픽셀 색을 다섯 색으로 바꿔 칠해 색 판정이 모양과 따로 맞는지 봄
#      (월드에는 색·모양 조합이 하나뿐이라 다른 조합은 이렇게만 시험할 수 있음)

import argparse
import glob
import math
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), 'ros2'))
import placard as pc  # noqa: E402

TRUTH = {-8.6: ('blue', 'square'), 0.0: ('green', 'circle'), 8.6: ('red', 'triangle')}
PLATE_N = 29.38
# 각 자리에서 온전히 보여야 하는 판 (11-30 프레임을 눈으로 확인)
EXPECT = {'d_look': [0.0], 'd_near': [0.0],
          'd_look_e': [0.0, 8.6], 'd_yaw_r': [0.0, 8.6],      # 서쪽 판은 화각 밖
          'd_look_w': [-8.6, 0.0], 'd_yaw_l': [-8.6, 0.0]}    # 동쪽 판은 화각 밖
#  합성 색: 교수님 COLORS 범위 한가운데 쯤의 BGR
PAINT = {'red': (40, 40, 220), 'green': (60, 170, 40), 'blue': (200, 60, 30),
         'yellow': (30, 220, 230), 'orange': (20, 130, 245)}


def world_east(truth, brg_deg):
    e0, n0, yaw = truth
    a = math.radians(yaw) - math.radians(brg_deg)       # ENU 각 (반시계 +). 방위는 우현 +
    if math.sin(a) <= 1e-3:
        return None
    t = (PLATE_N - n0) / math.sin(a)
    return e0 + t * math.cos(a)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dir', default=os.path.join(os.path.dirname(HERE), 'data', 'dock_frames'))
    ap.add_argument('--png', default=None)
    a = ap.parse_args()
    files = sorted(glob.glob(os.path.join(a.dir, '*.npz')))
    if not files:
        sys.exit('프레임 없음: python3 tools/grab_gate_frames.py --set dock')
    n_ok = n_wrong = n_found = 0
    for f in files:
        name = os.path.splitext(os.path.basename(f))[0]
        z = np.load(f, allow_pickle=True)
        det = pc.detect(z['img'], z['K'], z['T_base_cam'])
        parts, wrong, seen = [], 0, []
        for d in det:
            e = world_east(z['truth_enu'], d['bearing_deg'])
            bay = min(TRUTH, key=lambda x: abs(x - e)) if e is not None else None
            good = bay is not None and abs(bay - e) < 2.5 and TRUTH[bay] == (d['color'], d['shape'])
            wrong += not good
            seen.append(bay)
            parts.append('%s %s %+5.1f° e%+5.1f %s (s%.2f)' % (d['color'], d['shape'], d['bearing_deg'],
                                                             e if e is not None else 99, 'o' if good else 'X',
                                                             d['shape_score']))
        need = EXPECT.get(name, [-8.6, 0.0, 8.6])
        miss = [b for b in need if b not in seen]
        ok = wrong == 0 and not miss
        n_ok += ok
        n_wrong += wrong
        n_found += len(det)
        print('%-9s %s  %s%s' % (name, 'PASS' if ok else 'FAIL', ' | '.join(parts) or '(없음)',
                                 ('  놓침 %s' % miss) if miss else ''))
        if a.png:
            os.makedirs(a.png, exist_ok=True)
            img = z['img'].copy()
            for d in det:
                q = d['plate']['quad'].astype(np.int32)
                cv2.polylines(img, [q], True, (0, 200, 255), 2)
                cv2.putText(img, '%s %s' % (d['color'][:3], d['shape'][:3]), (int(q[0][0]), int(q[0][1]) - 4),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 1, cv2.LINE_AA)
            cv2.imwrite(os.path.join(a.png, name + '.png'), img)
    print('\n실제 프레임: 합격 %d / %d, 찾은 표식 %d, 오분류 %d' % (n_ok, len(files), n_found, n_wrong))

    # 합성: 기호 색 바꿔 칠하기 (WP1 자리 프레임, 판 셋)
    f = os.path.join(a.dir, 'd_wp1.npz')
    z = np.load(f, allow_pickle=True)
    hsv = cv2.cvtColor(z['img'], cv2.COLOR_BGR2HSV)
    base = pc.detect(z['img'], z['K'], z['T_base_cam'])
    n_syn = n_syn_ok = 0
    for col, bgr in PAINT.items():
        img = z['img'].copy()
        # 판 안의 채도 높은 픽셀(= 기호)만 칠함
        for d in base:
            x, y, w, h = d['plate']['box']
            roi = hsv[y:y + h, x:x + w]
            m = roi[:, :, 1] > pc.P['sym_s']
            sub = img[y:y + h, x:x + w]
            sub[m] = bgr
        det = pc.detect(img, z['K'], z['T_base_cam'])
        got = [(d['color'], d['shape']) for d in det]
        want = [(col, b['shape']) for b in base]
        n_syn += 1
        n_syn_ok += got == want
        print('합성 %-6s %s  %s' % (col, 'PASS' if got == want else 'FAIL', got))
    print('합성 색 바꾸기: 합격 %d / %d' % (n_syn_ok, n_syn))
    return 0 if (n_ok == len(files) and n_syn_ok == n_syn) else 1


if __name__ == '__main__':
    sys.exit(main())
