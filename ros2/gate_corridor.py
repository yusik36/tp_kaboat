#!/usr/bin/env python3
# gate_corridor.py  게이트 열을 "통로" 하나로 보고 목표점을 고르는 순수 함수 모음 (rclpy 없음)
#
#   출처가 된 생각: AMET 2026 피지카 physicar_planner/corridor.py (본인 작업, LabNote
#   "Corridor Planner (physicar_planner)"). 그쪽은 카메라 이미지 행마다 도로의 빈 구간을 찾았음.
#   여기는 물이 한 색이라 카메라에 통로가 안 보임 -> 같은 일을 라이다로 내려다본 평면에서 함
#
#     피지카                                   여기
#     blocked_mask: 도로인 것을 정의            빨강·초록으로 확인된 덩어리만 경계로 씀. 나머지는 장애물
#     MAX_PLAUSIBLE_SPAN                       덩어리 크기(부표 지름 1.5 m), 쌍 간격(게이트 폭 9 m)으로 거름
#     scan_corridor (행마다 좌우 폭)            게이트마다 통과 가능한 횡방향 구간 (band)
#     reachable ∩ survivable band             목표점까지 가는 직선이 앞 게이트들의 band 를 모두 지나야 함
#     pick_target -> pure_pursuit              목표점의 방위·거리만 냄. 선수각 지령은 Simulink (C2)
#
#   좌표계: 선체(base_link) x 선수 +, y 좌현 +, z 위 +  [m]
#   방위 출력은 우현 + [deg] (NED 선수각에 그대로 더하면 되는 부호)
#
#   이 파일은 ROS 를 모름. 노드(tp_gate_node.py)가 토픽을 받아 넘기고,
#   오프라인 검증(tools/test_gate_corridor.py)이 저장한 프레임으로 부름

import math

import numpy as np

try:
    import cv2
except ImportError:  # 라이다 쪽 함수만 쓸 때는 없어도 됨
    cv2 = None

# ── 상수 (월드 haeyangnuri.sdf, 요구조건 문서 7 장 실측) ─────────────────────
BUOY_R = 0.75          # 게이트 부표 반지름 [m]
GATE_W = 9.0           # 게이트 부표 중심 간격 [m] (가운데 넷 9.0, 요구조건 7-6)
HALF_BEAM = 1.2        # WAM-V 반폭 [m]
MARGIN = 0.8           # 접촉 여유 [m]. 0.4 로 둔 11-26 가제보 1 회차에 3 번 게이트에서 선체-부표 0.86 m (LOS 때 1.82)

P = dict(
    z_min=0.50,        # 선체 기준 이 높이 위 점만 씀. 물결 반사(고리)는 0.47 아래 (11-26 프레임 9 장)
    z_max=3.0,
    r_max=35.0,        # 이보다 먼 점은 줄 간격이 벌어져 부표가 2 점 이하로 잡힘
    self_x=3.5, self_y=2.0,   # 자기 배 상자 (선체 기준 |x|<, |y|<)
    eps=1.0,           # 덩어리 묶는 거리 [m]
    min_pts=2,
    max_ext=2.0,       # 덩어리 가로 크기 상한. 부표 1.5 m. 물 고리·벽은 2 m 를 넘음
    pair_tol=0.9,      # 빨강-초록 간격이 GATE_W ± 이 값일 때만 쌍. 이웃 게이트 대각선이 8.4 m 라 넓히면 안 됨
    pair_par=35.0,     # 게이트끼리 방향 차이 상한 [deg]. 대각선 쌍은 49 도 어긋남
    pair_face=70.0,    # 게이트 방향과 선수 차이 상한 [deg]. S 자 최대 25~30 도
    color_min_frac=0.15,          # 부표 자리 창에서 그 색 픽셀이 이 비율 이상이면 그 색
    L_max=6.0, L_min=3.0,         # 목표점 앞보기 거리 [m]. 10 m 이면 게이트 간격 5.5 m 의 두 배라 S 굽이에서
                                  # 안쪽을 잘라 3·5 번에서 중심에서 1.4 m 치우침 (11-26 가제보 2 회차)
    approach=8.0,                 # 첫 게이트 앞으로 늘이는 진입선 길이 [m]
)

# 카메라 색 문턱값: 교수님 TP_vrx_lite/tp_percep.py COLORS 를 그대로 옮김 (OpenCV HSV, H 0~179)
COLORS = {
    'red': [((0, 90, 60), (10, 255, 255)), ((170, 90, 60), (179, 255, 255))],
    'green': [((40, 60, 40), (85, 255, 255))],
}


# ── 라이다: 부표 후보 ─────────────────────────────────────────────────────────
def to_base(xyz, T_base_lidar):
    """라이다 좌표계 점 (N,3) 을 선체 좌표계로. inf/NaN(반사 없음) 은 버림."""
    xyz = np.asarray(xyz, float)
    xyz = xyz[np.isfinite(xyz).all(axis=1)]
    T = np.asarray(T_base_lidar, float)
    return xyz @ T[:3, :3].T + T[:3, 3]


def _components(pts2, eps):
    """평면 점들을 eps 안에서 이어지는 덩어리로 나눔 (격자 해시, scipy 없이)."""
    n = len(pts2)
    lab = -np.ones(n, int)
    if n == 0:
        return lab
    cell = np.floor(pts2 / eps).astype(int)
    grid = {}
    for i, c in enumerate(map(tuple, cell)):
        grid.setdefault(c, []).append(i)
    k = 0
    for s in range(n):
        if lab[s] >= 0:
            continue
        lab[s] = k
        stack = [s]
        while stack:
            i = stack.pop()
            cx, cy = cell[i]
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    for j in grid.get((cx + dx, cy + dy), ()):
                        if lab[j] < 0 and (pts2[j, 0] - pts2[i, 0]) ** 2 + (pts2[j, 1] - pts2[i, 1]) ** 2 <= eps * eps:
                            lab[j] = k
                            stack.append(j)
        k += 1
    return lab


def buoy_candidates(b, p=P):
    """선체 좌표 점군에서 부표 크기 덩어리를 찾음.

    돌려주는 것: [{'x','y' (부표 중심 추정), 'zmax', 'n', 'ext', 'big'}, ...] 가까운 것부터
      big=True 는 부표보다 큰 덩어리 (벽·기둥·물 고리). 통로 경계로 쓰지 않고 장애물로만 남김
    라이다는 부표 앞면만 보므로 덩어리 평균을 방사방향으로 반지름의 0.8 배 밀어 중심으로 삼음
    (11-26 프레임에서 중심 오차 0.1~0.5 m)
    """
    r = np.hypot(b[:, 0], b[:, 1])
    keep = ((b[:, 2] > p['z_min']) & (b[:, 2] < p['z_max']) & (r < p['r_max'])
            & ~((np.abs(b[:, 0]) < p['self_x']) & (np.abs(b[:, 1]) < p['self_y'])))
    q = b[keep]
    lab = _components(q[:, :2], p['eps'])
    out = []
    for k in range(lab.max() + 1 if len(lab) else 0):
        c = q[lab == k]
        if len(c) < p['min_pts']:
            continue
        ext = float(np.ptp(c[:, :2], axis=0).max())
        mx, my = c[:, 0].mean(), c[:, 1].mean()
        rr = math.hypot(mx, my)
        push = 0.8 * BUOY_R if ext <= p['max_ext'] else 0.0
        out.append(dict(x=mx + push * mx / rr, y=my + push * my / rr, zmax=float(c[:, 2].max()),
                        n=int(len(c)), ext=ext, big=ext > p['max_ext'], color='unknown'))
    out.sort(key=lambda o: math.hypot(o['x'], o['y']))
    return out


# ── 카메라: 색 이름표 ─────────────────────────────────────────────────────────
def color_masks(bgr):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    out = {}
    for name, rngs in COLORS.items():
        m = np.zeros(hsv.shape[:2], np.uint8)
        for lo, hi in rngs:
            m |= cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
        out[name] = m > 0
    return out


def project(pt_base, K, T_base_cam):
    """선체 좌표 점을 화면 (u, v) 로. 카메라 프레임은 선체와 같은 축(x 앞)이라 광학축 변환을 여기서 함.
    카메라 뒤면 None."""
    T = np.asarray(T_base_cam, float)
    pc = T[:3, :3].T @ (np.asarray(pt_base, float) - T[:3, 3])
    if pc[0] < 0.5:
        return None
    fx, fy, cx, cy = K[0][0], K[1][1], K[0][2], K[1][2]
    return cx - fx * pc[1] / pc[0], cy - fy * pc[2] / pc[0], pc[0]


def label_colors(cands, bgr, K, T_base_cam, p=P):
    """부표 후보마다 화면의 그 자리를 보고 색을 붙임. 화면 밖·가림·애매하면 'unknown' 그대로.

    가림: 더 가까운 후보가 같은 화면 자리를 덮으면 그 픽셀은 이 후보의 것이 아님 -> 덮인 부분을 빼고 셈
    """
    if bgr is None:
        return cands
    masks = color_masks(bgr)
    H, W = bgr.shape[:2]
    taken = np.zeros((H, W), bool)          # 가까운 부표가 이미 차지한 픽셀
    for c in cands:                          # 가까운 것부터 (buoy_candidates 정렬 순서)
        if c['big']:
            continue
        # 창 = 수면(선체 z 0)부터 부표 꼭대기(z 1.6)까지, 가로는 지름. zmax 로 중심을 잡으면
        # 라이다 줄 간격 때문에 꼭대기를 낮게 봐서 창이 부표 아래로 내려감 (11-26 g12 그림)
        top = project((c['x'], c['y'], 1.6), K, T_base_cam)
        bot = project((c['x'], c['y'], 0.0), K, T_base_cam)
        if top is None or bot is None:
            continue
        u, d = top[0], top[2]
        rad = K[0][0] * BUOY_R / d
        u0, u1 = int(u - rad), int(u + rad) + 1
        v0, v1 = int(top[1]), int(bot[1]) + 1
        if u1 <= 0 or u0 >= W or v1 <= 0 or v0 >= H:
            continue
        # 화면 가장자리에 60 % 넘게 잘린 부표는 판정하지 않음
        if (min(u1, W) - max(u0, 0)) < 0.4 * (u1 - u0):
            continue
        u0, u1, v0, v1 = max(u0, 0), min(u1, W), max(v0, 0), min(v1, H)
        free = ~taken[v0:v1, u0:u1]
        area = max(int(free.sum()), 1)
        frac = {k: float((m[v0:v1, u0:u1] & free).sum()) / area for k, m in masks.items()}
        best = max(frac, key=frac.get)
        others = [f for k, f in frac.items() if k != best]
        if frac[best] >= p['color_min_frac'] and frac[best] > 2.0 * max(others + [0.0]):
            c['color'] = best
        c['frac'] = frac
        taken[v0:v1, u0:u1] = True
    return cands


# ── 쌍 짓기와 통로 ────────────────────────────────────────────────────────────
def _gate_from(red, grn):
    """빨강·초록 중심으로 게이트 하나. d = 지나는 방향(빨강이 우현이 되는 쪽), lat = 좌현 쪽 단위벡터."""
    r = np.array([red['x'], red['y']])
    g = np.array([grn['x'], grn['y']])
    lat = (g - r) / np.linalg.norm(g - r)
    d = np.array([lat[1], -lat[0]])            # lat 를 시계로 90 도 돌리면 앞 (좌현 (0,1) -> (1,0))
    half = np.linalg.norm(g - r) / 2.0 - BUOY_R - HALF_BEAM - MARGIN
    return dict(c=(r + g) / 2.0, d=d, lat=lat, w=float(np.linalg.norm(g - r)), half=float(half),
                red=red, green=grn, virtual=False)


def pair_gates(cands, p=P, heading_hint=None):
    """색이 붙은 부표를 게이트로 묶음.

    서로 가장 가까운 빨강-초록 짝 중 간격이 pair_min~pair_max 인 것만 (피지카 MAX_PLAUSIBLE_SPAN 과 같은 역할)
    짝 없는 부표 하나는 가상 게이트로: 반 폭만큼 통로 쪽으로 띄운 점을 중심으로 삼음 (ONE_SIDE)
      그 '통로 쪽' 방향은 heading_hint (선체 좌표 단위벡터, 없으면 선수 (1,0)) 에 수직
    """
    reds = [c for c in cands if c['color'] == 'red']
    grns = [c for c in cands if c['color'] == 'green']
    dist = lambda a, b: math.hypot(a['x'] - b['x'], a['y'] - b['y'])
    h = np.array(heading_hint if heading_hint is not None else (1.0, 0.0), float)
    h /= np.linalg.norm(h)
    port = np.array([-h[1], h[0]])
    cos_face = math.cos(math.radians(p['pair_face']))
    cos_par = math.cos(math.radians(p['pair_par']))
    # 간격이 맞고 선수 쪽을 향하는 쌍을 모두 후보로
    pool = []
    for i, r in enumerate(reds):
        for j, g in enumerate(grns):
            err = abs(dist(r, g) - GATE_W)
            if err > p['pair_tol']:
                continue
            gt = _gate_from(r, g)
            if abs(float(np.dot(gt['d'], h))) < cos_face:      # 옆으로 누운 쌍 (선수와 70 도 넘게 어긋남)
                continue
            pool.append((err, i, j, gt))
    # 후보 하나씩을 기준으로, 그와 평행한 쌍을 오차 작은 순으로 겹치지 않게 모음. 가장 많이 모인 묶음을 씀
    #   오차 순으로 하나씩 고르면 대각선(8.4 m)이 진짜 쌍(추정 9.6 m)보다 먼저 뽑히는 일이 있었음 (11-26 off_e)
    #   진짜 게이트들은 서로 평행하고 대각선은 49 도 어긋나므로, 평행한 쌍이 많이 모이는 쪽이 진짜
    pool.sort(key=lambda t: t[0])
    best = ([], 0.0)
    for _, _, _, anchor in pool:
        sel, ur, ug, tot = [], set(), set(), 0.0
        for err, i, j, gt in pool:
            if i in ur or j in ug or float(np.dot(gt['d'], anchor['d'])) < cos_par:
                continue
            sel.append(gt)
            ur.add(i)
            ug.add(j)
            tot += err
        if len(sel) > len(best[0]) or (len(sel) == len(best[0]) and tot < best[1]):
            best = (sel, tot)
    gates = best[0]
    used_r = {id(g['red']) for g in gates}
    used_g = {id(g['green']) for g in gates}
    # 짝 추론: 색이 붙은 부표의 규정된 쪽(초록이면 우현, 빨강이면 좌현)으로 GATE_W ± pair_tol 떨어진 곳에
    #   색 모르는 라이다 부표가 있으면 그것을 짝으로 봄. 출발점(1 번 6 m 앞)에서 1 번 빨강은 카메라 43 도라
    #   화각(반각 40 도) 밖이어서 끝내 색이 안 붙음 (11-26 순간이동 시험). 라이다 위치는 실측이므로 가상 게이트가 아님
    unk = [c for c in cands if c['color'] == 'unknown' and not c['big']]
    for c in reds + grns:
        if id(c) in used_r or id(c) in used_g:
            continue
        want = port if c['color'] == 'red' else -port      # 짝이 있어야 할 쪽
        best_u, best_e = None, p['pair_tol']
        for u in unk:
            if u.get('_used'):
                continue
            v = np.array([u['x'] - c['x'], u['y'] - c['y']])
            dd = float(np.linalg.norm(v))
            if abs(dd - GATE_W) < best_e and float(np.dot(v, want)) > 0.7 * dd:
                best_u, best_e = u, abs(dd - GATE_W)
        if best_u is None:
            continue
        gt = _gate_from(c, best_u) if c['color'] == 'red' else _gate_from(best_u, c)
        if gates and float(np.dot(gt['d'], gates[0]['d'])) < cos_par:
            continue
        gt['inferred'] = True
        best_u['_used'] = True
        gates.append(gt)
        (used_r if c['color'] == 'red' else used_g).add(id(c))
    for c in reds:
        if id(c) not in used_r:
            v = dict(x=c['x'] + GATE_W * port[0], y=c['y'] + GATE_W * port[1])
            gt = _gate_from(c, v)
            gt['virtual'] = True
            gates.append(gt)
    for c in grns:
        if id(c) not in used_g:
            v = dict(x=c['x'] - GATE_W * port[0], y=c['y'] - GATE_W * port[1])
            gt = _gate_from(v, c)
            gt['virtual'] = True
            gates.append(gt)
    return gates


def ahead(gates, boat=(0.0, 0.0)):
    """배가 아직 들어가지 않은 게이트만, 가는 방향 순서로 (배→게이트 중심을 d 에 내린 값이 양수)."""
    b = np.asarray(boat, float)
    out = [g for g in gates if float(np.dot(g['c'] - b, g['d'])) > 0.0]
    out.sort(key=lambda g: np.linalg.norm(g['c'] - b))
    # 가상 게이트는 가장 가까운 진짜 게이트보다 앞에 있을 때만 씀 (멀리 외톨이 부표가 만든 가상 게이트는 잡음)
    # 진짜 게이트와 5 m 안에서 겹치는 가상 게이트도 버림 (한쪽만 보이던 것이 짝을 찾은 경우)
    real = [g for g in out if not g['virtual']]
    if real:
        r0 = float(np.linalg.norm(real[0]['c'] - b))
        out = [g for g in out if not g['virtual']
               or (float(np.linalg.norm(g['c'] - b)) < r0
                   and all(np.linalg.norm(g['c'] - r['c']) > 5.0 for r in real))]
    else:
        out = out[:1]
    return out


def _chord_clear(a, t, cands, clear):
    """선분 a->t 가 모든 덩어리(색 모름·큰 것 포함)에서 clear 이상 떨어지는가.
    피지카에서 콘을 '통로가 좁아진 곳'으로만 다룬 것과 같음: 회피 모드 없이 목표점 선택에서 걸러짐"""
    seg = t - a
    Ls = float(np.dot(seg, seg))
    for c in cands:
        q = np.array([c['x'], c['y']])
        s = 0.0 if Ls == 0 else min(max(float(np.dot(q - a, seg)) / Ls, 0.0), 1.0)
        if float(np.linalg.norm(a + s * seg - q)) < clear + (0.5 * c['ext'] if c['big'] else 0.0):
            return False
    return True


def _crosses_ok(a, t, g):
    """선분 a->t 가 게이트 g 의 선(c 를 지나고 lat 방향)을 지나는 곳이 band 안인가. 안 지나면 True."""
    da, dt = float(np.dot(a - g['c'], g['d'])), float(np.dot(t - g['c'], g['d']))
    if da * dt > 0.0 or da == dt:
        return True
    s = da / (da - dt)
    x = a + s * (t - a)
    return abs(float(np.dot(x - g['c'], g['lat']))) <= max(g['half'], 0.0)


def pick_target(gates, p=P, boat=(0.0, 0.0), cands=()):
    """앞 게이트 중심들을 이은 꺾은선 위에서 목표점을 고름.

    꺾은선 = [첫 게이트 앞 approach m 진입점] -> c1 -> c2 -> ...
      진입점을 두는 까닭: 게이트를 비스듬히 들어가면 여유가 줄어듦 (요구조건: 25 도로 지날 때 가장 빠듯함)
    배를 꺾은선에 내린 점에서 앞보기 L 만큼 간 점이 목표. L 은 L_max 에서 줄여 가며,
    배->목표 직선이 앞 게이트들의 band 를 모두 지나는 가장 긴 값 (피지카 reachable ∩ survivable 을 한 번에)

    돌려주는 것: dict(state, bearing_deg (우현+), range, target (x,y), n_ahead) 또는 state='LOST'
    """
    b = np.asarray(boat, float)
    if not gates:
        return dict(state='LOST', bearing_deg=0.0, range=0.0, target=None, n_ahead=0)
    g0 = gates[0]
    pts = [g0['c'] - p['approach'] * g0['d']] + [g['c'] for g in gates]
    # 배를 꺾은선에 내림
    best = (1e9, 0, 0.0)
    for i in range(len(pts) - 1):
        a, c = pts[i], pts[i + 1]
        seg = c - a
        Ls = float(np.dot(seg, seg))
        s = 0.0 if Ls == 0 else min(max(float(np.dot(b - a, seg)) / Ls, 0.0), 1.0)
        dd = float(np.linalg.norm(a + s * seg - b))
        if dd < best[0]:
            best = (dd, i, s)
    _, i0, s0 = best

    def walk(L):
        i, s = i0, s0
        rem = L
        while True:
            a, c = pts[i], pts[i + 1]
            seg_len = float(np.linalg.norm(c - a))
            left = (1.0 - s) * seg_len
            if rem <= left or i + 2 >= len(pts):
                t = min(s + (rem / seg_len if seg_len > 0 else 0.0), 1.0)
                return a + t * (c - a)
            rem -= left
            i, s = i + 1, 0.0

    L = p['L_max']
    tgt = walk(L)
    clear = BUOY_R + HALF_BEAM + MARGIN      # band 와 같은 여유를 목표 직선에도
    ok = lambda t: all(_crosses_ok(b, t, g) for g in gates) and _chord_clear(b, t, cands, clear)
    while L > p['L_min'] and not ok(tgt):
        L -= 0.5
        tgt = walk(L)
    blocked = not ok(tgt)          # 가장 짧게 봐도 막힘: 상태로 알려 Simulink 가 감속·대체 경로를 고르게 함
    v = tgt - b
    state = 'BLOCKED' if blocked else ('ONE_SIDE' if g0['virtual'] else 'OK')
    return dict(state=state, bearing_deg=-math.degrees(math.atan2(v[1], v[0])),
                range=float(np.linalg.norm(v)), target=(float(tgt[0]), float(tgt[1])),
                n_ahead=len(gates), L=L)


def process(xyz, T_base_lidar, bgr=None, K=None, T_base_cam=None, p=P):
    """한 프레임 전체: 점군(+영상) -> 후보, 게이트, 목표. 노드와 오프라인 검증이 같은 함수를 부름."""
    b = to_base(xyz, T_base_lidar)
    cands = buoy_candidates(b, p)
    if bgr is not None:
        label_colors(cands, bgr, K, T_base_cam, p)
    gates = ahead(pair_gates(cands, p))
    return cands, gates, pick_target(gates, p, cands=cands)


# ── 디버그 그림 (발표·녹화용. 계산에는 안 씀) ──────────────────────────────

def draw_overlay(bgr, cands, gates, tgt, K, T_base_cam):
    """계산 결과를 카메라 화면에 그림. AMET 피지카 화면처럼 통로가 보이게 함.
    부표 상자 = 라이다 위치를 투영(색 = 붙은 이름표), 파랑 선 = 게이트 band(지나갈 수 있는 폭),
    하늘색 = 이웃 band 사이 통로, 보라 = 배 -> 목표점. 가상 게이트(한쪽 부표 추론)는 주황"""
    img = bgr.copy()

    def gnd(x, y):
        q = project((x, y, 0.0), K, T_base_cam)
        if q is None:
            return None
        return (int(round(q[0])), int(round(q[1])))

    for c in cands:
        if c.get('big'):
            continue
        top = project((c['x'], c['y'], 1.6), K, T_base_cam)
        bot = project((c['x'], c['y'], 0.0), K, T_base_cam)
        if top is None or bot is None:
            continue
        rad = int(K[0][0] * BUOY_R / top[2])
        col = {'red': (0, 0, 255), 'green': (0, 200, 0)}.get(c['color'], (200, 200, 200))
        cv2.rectangle(img, (int(top[0] - rad), int(top[1])), (int(top[0] + rad), int(bot[1])), col, 2)

    ends = []
    for g in sorted([g for g in gates if g['c'][0] > 0.5], key=lambda g: g['c'][0]):
        e1, e2 = g['c'] + g['half'] * g['lat'], g['c'] - g['half'] * g['lat']
        p1, p2 = gnd(*e1), gnd(*e2)
        if p1 and p2:
            ends.append((p1, p2, g['virtual']))
    if len(ends) > 1:
        fill = img.copy()
        for (a1, a2, _), (b1, b2, _) in zip(ends, ends[1:]):
            cv2.fillPoly(fill, [np.array([a1, a2, b2, b1], np.int32)], (255, 200, 0))
        img = cv2.addWeighted(fill, 0.35, img, 0.65, 0)
    for p1, p2, virt in ends:
        cv2.line(img, p1, p2, (0, 165, 255) if virt else (255, 60, 0), 3)

    if tgt.get('target') is not None:
        t = np.asarray(tgt['target'], float)
        pts = [gnd(*(t * s)) for s in np.linspace(0.15, 1.0, 30)]
        pts = [q for q in pts if q]
        for a, b in zip(pts, pts[1:]):
            cv2.line(img, a, b, (255, 0, 255), 3)
        if pts:
            cv2.drawMarker(img, pts[-1], (255, 0, 255), cv2.MARKER_STAR, 24, 3)
    cv2.putText(img, '%s  brg %+.1f deg  gates %d' % (tgt['state'], tgt['bearing_deg'], len(gates)),
                (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2, cv2.LINE_AA)
    return img
