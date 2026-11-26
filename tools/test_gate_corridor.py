#!/usr/bin/env python3
# test_gate_corridor.py  저장한 프레임으로 gate_corridor.py 를 검증 (가제보 불필요)
#
#   python3 tools/test_gate_corridor.py            # 검사만
#   python3 tools/test_gate_corridor.py --png      # data/gate_frames/<이름>_dbg.png 도 씀 (카메라 + 위에서 본 그림)
#
#   정답은 월드 좌표(haeyangnuri.sdf)와 저장 때 옮긴 자리(truth_enu). 가라앉히는 동안 배가 조금 밀리므로
#   위치 허용오차를 넉넉히 둠
#
#   검사 항목 (프레임마다)
#     A 정답 부표 25 m 안에 있는 것 중 후보로 잡힌 비율 >= 0.8
#     B 색이 붙은 후보는 전부 정답 색과 같음 (틀린 색 0 개: 빨강·초록을 바꿔 달면 게이트를 거꾸로 지남)
#     C 진짜(가상 아님) 게이트의 중심이 정답 게이트 중심 1.0 m 안
#     D 목표 상태가 LOST 가 아님 (모든 자리에서 게이트가 하나는 보이게 골랐음)
#     E 배->목표 직선이 지나는 정답 게이트선의 교점이 정답 band 안 (부표에 닿지 않음)

import argparse
import glob
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, 'ros2'))
import gate_corridor as gc  # noqa: E402

GX = [0.0, 2.6, 2.6, 0.0, -2.6, -2.6]
GY = [-26.0, -20.5, -15.0, -9.5, -4.0, 1.5]


def truth_in_base(truth_enu):
    e, n, yaw = truth_enu
    ps = math.radians(yaw)

    def tb(x, y):
        de, dn = x - e, y - n
        return np.array([math.cos(ps) * de + math.sin(ps) * dn, -math.sin(ps) * de + math.cos(ps) * dn])

    buoys = []
    gates = []
    for gx, gy in zip(GX, GY):
        r, g = tb(gx + 4.5, gy), tb(gx - 4.5, gy)
        buoys += [('red', r), ('green', g)]
        gates.append(gc._gate_from(dict(x=r[0], y=r[1]), dict(x=g[0], y=g[1])))
    return buoys, gates


def check(name, d, png=False):
    cands, gates, tgt = gc.process(d['xyz'], d['T_base_lidar'], d['img'], d['K'], d['T_base_cam'])
    buoys, tgates = truth_in_base(d['truth_enu'])
    res = {}

    # 앞쪽만 셈: 뒤쪽 부표는 자기 배 구조물에 가려 덜 잡히고, 통로 선택에도 쓰지 않음
    #   18 m 너머는 라이다 줄 간격(2 도 -> 0.6 m)이 벌어져 부표가 0~2 점. 앞보기 10 m 에는 필요 없는 거리
    near = [(c, p) for c, p in buoys if p[0] > 0.0 and 1.0 < np.linalg.norm(p) < 18.0]
    hit = 0
    wrong = 0
    for col, p in near:
        m = [c for c in cands if not c['big'] and math.hypot(c['x'] - p[0], c['y'] - p[1]) < 1.2]
        if m:
            hit += 1
            if m[0]['color'] not in ('unknown', col):
                wrong += 1
    res['A'] = (hit / max(len(near), 1) >= 0.8, '%d/%d' % (hit, len(near)))
    res['B'] = (wrong == 0, 'wrong %d' % wrong)

    errs = []
    for g in gates:
        if g['virtual']:
            continue
        errs.append(min(np.linalg.norm(g['c'] - t['c']) for t in tgates))
    res['C'] = (all(e < 1.0 for e in errs), 'real %d, max err %.2f' % (len(errs), max(errs) if errs else 0))
    res['D'] = (tgt['state'] != 'LOST', tgt['state'])
    ok_e = True
    if tgt['target'] is not None:
        t = np.array(tgt['target'])
        for g in tgates:
            g = dict(g)
            g['half'] = g['w'] / 2.0 - gc.BUOY_R - gc.HALF_BEAM   # 정답 band: 여유(MARGIN) 없이 닿지만 않으면
            if not gc._crosses_ok(np.zeros(2), t, g):
                ok_e = False
    res['E'] = (ok_e, 'brg %+.1f deg, R %.1f m, L %.1f' % (tgt['bearing_deg'], tgt['range'], tgt.get('L', 0)))

    ok = all(v[0] for v in res.values())
    colors = sum(1 for c in cands if c['color'] != 'unknown')
    print('%-6s %s  후보 %2d (색 %2d)  게이트 %d (가상 %d)  | %s'
          % (name, 'PASS' if ok else 'FAIL', len(cands), colors, len(gates),
             sum(g['virtual'] for g in gates),
             '  '.join('%s:%s %s' % (k, 'o' if v[0] else 'X', v[1]) for k, v in res.items())))
    if png:
        draw(name, d, cands, gates, tgt, buoys)
    return ok


def draw(name, d, cands, gates, tgt, buoys):
    import cv2
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    img = d['img'].copy()
    for c in cands:
        if c['big']:
            continue
        top = gc.project((c['x'], c['y'], 1.6), d['K'], d['T_base_cam'])
        bot = gc.project((c['x'], c['y'], 0.0), d['K'], d['T_base_cam'])
        if top is None or bot is None:
            continue
        rad = int(d['K'][0][0] * gc.BUOY_R / top[2])
        col = {'red': (0, 0, 255), 'green': (0, 200, 0)}.get(c['color'], (200, 200, 200))
        cv2.rectangle(img, (int(top[0] - rad), int(top[1])), (int(top[0] + rad), int(bot[1])), col, 1)
    fig, ax = plt.subplots(1, 2, figsize=(12, 5), dpi=110)
    ax[0].imshow(img[:, :, ::-1])
    ax[0].set_title('%s camera (box = lidar buoy projected, color = label)' % name, fontsize=9)
    ax[0].axis('off')
    a = ax[1]
    for col, p in buoys:
        a.plot(-p[1], p[0], 'o', mfc='none', mec='r' if col == 'red' else 'g', ms=10)
    for c in cands:
        mk = {'red': 'r', 'green': 'g'}.get(c['color'], 'k')
        a.plot(-c['y'], c['x'], 'x' if c['big'] else '.', color=mk, ms=8)
    for g in gates:
        e1, e2 = g['c'] + g['half'] * g['lat'], g['c'] - g['half'] * g['lat']
        a.plot([-e1[1], -e2[1]], [e1[0], e2[0]], '-', color='orange' if g['virtual'] else 'b', lw=3)
    if tgt['target'] is not None:
        a.plot([0, -tgt['target'][1]], [0, tgt['target'][0]], 'm-', lw=2)
        a.plot(-tgt['target'][1], tgt['target'][0], 'm*', ms=14)
    a.plot(0, 0, 'ks', ms=8)
    a.set_xlim(-15, 15)
    a.set_ylim(-8, 30)
    a.set_aspect('equal')
    a.grid(alpha=0.3)
    a.set_xlabel('starboard + [m]')
    a.set_ylabel('bow + [m]')
    a.set_title('top view: o truth, . lidar buoy (color label), x big blob, bar = band, * target\n'
                'state %s, bearing %+.1f deg (stbd +)' % (tgt['state'], tgt['bearing_deg']), fontsize=9)
    fig.tight_layout()
    out = os.path.join(ROOT, 'data', 'gate_frames', name + '_dbg.png')
    fig.savefig(out)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--png', action='store_true')
    ap.add_argument('--dir', default=os.path.join(ROOT, 'data', 'gate_frames'))
    a = ap.parse_args()
    files = sorted(f for f in glob.glob(os.path.join(a.dir, '*.npz')))
    if not files:
        sys.exit('프레임 없음. tools/grab_gate_frames.py 먼저')
    n_ok = 0
    for f in files:
        name = os.path.splitext(os.path.basename(f))[0]
        n_ok += check(name, np.load(f), a.png)
    print('\n%d / %d 프레임 통과' % (n_ok, len(files)))
    sys.exit(0 if n_ok == len(files) else 1)


if __name__ == '__main__':
    main()
