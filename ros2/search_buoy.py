#!/usr/bin/env python3
# search_buoy.py  탐색 부표(빨강·초록·노랑) 인지 순수 함수 (rclpy 없음)
#
#   생각 (2026-11-30 사용자 설계): 카메라는 틸팅이 안 되니 부표를 화면 한가운데 붙잡아 둔 채
#   옆걸음(sway)으로 돌면 부표가 화각 밖으로 나가지 않음 -> 선회 내내 색과 위치를 계속 볼 수 있음.
#   이 파일은 "지금 화면에서 그 색 부표가 어느 방위·거리에 있나" 만 답함. 선회 지령은 Simulink (C2)
#
#   방법
#     1. 카메라: 색마다 가장 큰 덩어리 -> 광선 방위 (교수님 TP_vrx_lite/tp_percep.py 의 COLORS·열림닫힘을 따름)
#     2. 라이다: 그 광선 방위 창 안의 점 중 가장 앞면 -> 거리. 부표 지름은 덩어리 폭에서 추정해 중심으로 밈
#        (게이트 쪽 buoy_candidates 는 지름 1.5 m 를 가정하는데, 초록 탐색 부표는 W09 로이터 기둥이라 크기가 다를 수 있음)
#     라이다 창에 점이 없으면 그 색은 valid=0 (방위만으로는 반경을 못 맞춤)
#
#   좌표계: 선체(base_link) x 선수 +, y 좌현 +, z 위 +  [m].  방위 출력은 우현 + [deg] (gate_corridor 와 같음)

import math

import numpy as np

try:
    import cv2
except ImportError:
    cv2 = None

# 교수님 tp_percep.py COLORS 에서 탐색 세 색만 (OpenCV HSV, H 0~179)
COLORS = {
    'red': [((0, 90, 60), (10, 255, 255)), ((170, 90, 60), (179, 255, 255))],
    'green': [((40, 60, 40), (85, 255, 255))],
    'yellow': [((22, 90, 90), (34, 255, 255))],
}
ORDER = ('red', 'green', 'yellow')      # /tp/buoys 안의 순서. setup.m 의 탐색 순서(k = 1, 2, 3)와 같음

P = dict(
    min_area=150,      # 이보다 작은 덩어리는 버림 [px]. see_search.py 는 8 m 에서 300 이지만 20 m 밖에서도 잡으려고 낮춤
    z_min=0.50,        # 물결 반사 고리 아래를 버림 (gate_corridor 와 같은 근거)
    z_max=4.0,
    r_min=1.0, r_max=35.0,
    self_x=3.5, self_y=2.0,
    az_pad=1.0,        # 광선 창 여유 [deg]
    depth=1.5,         # 가장 앞 점에서 이만큼 안쪽까지를 같은 물체 앞면으로 봄 [m]
    min_pts=2,
    rad_min=0.2, rad_max=1.5,   # 부표 반지름 추정 범위 [m]
)


def masks(bgr):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    out = {}
    for name in ORDER:
        m = np.zeros(hsv.shape[:2], np.uint8)
        for lo, hi in COLORS[name]:
            m |= cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, k)      # 물결 반사 점 지우기 (tp_percep 와 같음)
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, k)
        out[name] = m
    return out


def biggest_blob(mask, min_area):
    """가장 큰 연결 덩어리 (u0, u1, v0, v1, area, uc). 없으면 None."""
    n, lab, st, cen = cv2.connectedComponentsWithStats(mask, connectivity=8)
    best = None
    for i in range(1, n):
        a = int(st[i, cv2.CC_STAT_AREA])
        if a >= min_area and (best is None or a > best[4]):
            x, y, w, h = st[i, 0], st[i, 1], st[i, 2], st[i, 3]
            best = (int(x), int(x + w), int(y), int(y + h), a, float(cen[i, 0]))
    return best


def ray_az(u, v, K, T_base_cam):
    """화면 (u, v) 를 지나는 광선의 선체 좌표 수평 방위 [rad, 좌현 +] (카메라 위치에서 잰 것)."""
    fx, fy, cx, cy = K[0][0], K[1][1], K[0][2], K[1][2]
    d = np.array([1.0, (cx - u) / fx, (cy - v) / fy])     # 카메라 프레임은 선체와 같은 축 (gate_corridor.project 와 같은 가정)
    db = np.asarray(T_base_cam, float)[:3, :3] @ d
    return math.atan2(db[1], db[0])


def locate(b, blob, K, T_base_cam, p=P):
    """덩어리 하나를 라이다 점(선체 좌표 b)으로 위치를 잡음. 없으면 None.

    돌려주는 것: dict(bearing_deg 우현 +, range [m] 선체 원점에서 부표 중심, rad 반지름 추정, n 점 수)
    """
    u0, u1, v0, v1, area, uc = blob
    vm = 0.5 * (v0 + v1)
    T = np.asarray(T_base_cam, float)
    tc = T[:3, 3]
    a_c = ray_az(uc, vm, K, T)
    a_l = ray_az(u0, vm, K, T)
    a_r = ray_az(u1, vm, K, T)
    half = 0.5 * abs(a_l - a_r) + math.radians(p['az_pad'])
    rr = np.hypot(b[:, 0], b[:, 1])
    keep = ((b[:, 2] > p['z_min']) & (b[:, 2] < p['z_max']) & (rr > p['r_min']) & (rr < p['r_max'])
            & ~((np.abs(b[:, 0]) < p['self_x']) & (np.abs(b[:, 1]) < p['self_y'])))
    q = b[keep]
    if len(q) == 0:
        return None
    dx, dy = q[:, 0] - tc[0], q[:, 1] - tc[1]
    az = np.arctan2(dy, dx)
    da = np.abs(np.arctan2(np.sin(az - a_c), np.cos(az - a_c)))
    rng = np.hypot(dx, dy)
    sel = (da <= half) & (dx > 0.5)
    if sel.sum() < p['min_pts']:
        return None
    r_front = float(rng[sel].min())
    face = sel & (rng <= r_front + p['depth'])
    if face.sum() < p['min_pts']:
        return None
    # 반지름: 덩어리가 가로로 차지한 각의 반을 앞면 거리에 곱함 (덩어리가 화면 끝에 잘렸으면 작게 나옴 -> 범위로 묶음)
    rad = min(max(r_front * math.tan(0.5 * abs(a_l - a_r)), p['rad_min']), p['rad_max'])
    # 중심 = 카메라에서 광선 방향으로 (앞면 거리 + 반지름)
    rc = r_front + rad
    cxb = tc[0] + rc * math.cos(a_c)
    cyb = tc[1] + rc * math.sin(a_c)
    return dict(bearing_deg=-math.degrees(math.atan2(cyb, cxb)), range=math.hypot(cxb, cyb),
                rad=rad, n=int(face.sum()), area=int(area))


def detect(b, bgr, K, T_base_cam, p=P):
    """세 색 각각의 결과 dict (못 찾으면 None). b 는 선체 좌표 점군 (N,3)."""
    out = {c: None for c in ORDER}
    if bgr is None:
        return out
    ms = masks(bgr)
    for c in ORDER:
        blob = biggest_blob(ms[c], p['min_area'])
        if blob is None:
            continue
        r = locate(b, blob, K, T_base_cam, p)
        if r is not None:
            r['blob'] = blob
            out[c] = r
    return out


# ── 디버그 그림 (발표·녹화용. 계산에는 안 씀) ──────────────────────────────
BOX = {'red': (0, 0, 255), 'green': (0, 200, 0), 'yellow': (0, 220, 255)}


def draw_overlay(bgr, res):
    """detect 결과를 카메라 화면에 그림: 색마다 잡은 덩어리 상자 + 라이다로 잰 거리·방위.
    가운데 세로선 = 선수 방향. 옆걸음 선회는 이 선에 부표를 붙잡아 둔 채 돎"""
    img = bgr.copy()
    h, w = img.shape[:2]
    cv2.line(img, (w // 2, 0), (w // 2, h), (255, 255, 255), 1, cv2.LINE_AA)
    for c in ORDER:
        r = res.get(c)
        if not r:
            continue
        u0, u1, v0, v1 = r['blob'][:4]
        cv2.rectangle(img, (u0, v0), (u1, v1), BOX[c], 2)
        txt = '%s %.1f m %+.1f deg' % (c.upper(), r['range'], r['bearing_deg'])
        ty = v0 - 8 if v0 > 24 else v1 + 20
        cv2.putText(img, txt, (u0, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(img, txt, (u0, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.55, BOX[c], 1, cv2.LINE_AA)
    return img
