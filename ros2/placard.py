#!/usr/bin/env python3
# placard.py  도킹 표식(색 5 x 모양 3) 인식 순수 함수 (rclpy 없음)
#
#   임무설명 Ⅲ: 모양 셋(삼각형·원형·네모) x 색 다섯(빨강·초록·파랑·주황·노랑) 임의 조합.
#   색만 보거나 모양만 보면 깨짐 (요구조건 3-3, see_placard.py 머리말)
#
#   교수님 tp_percep.shape_of 는 꼭짓점 수·채움률로만 갈라 "기울어지면 틀린다" 고 적혀 있음.
#   여기는 (사용자 결정 11-30) OpenCV 라이브러리의 모양 비교를 씀
#     1. 흰 판부터 찾음. 바로 색으로 찾으면 주황 기둥·파랑 도크 벽·바다가 표식으로 잡힘 (11-30 프레임)
#     2. 판의 네 꼭짓점(approxPolyDP)으로 cv2.getPerspectiveTransform -> 정면 정사각형으로 폄 (비스듬히 봐도 됨)
#     3. 편 판 안의 기호 윤곽을 기준 윤곽(정삼각형·원·정사각형)과 cv2.matchShapes(Hu 모멘트, 회전·크기 불변)로 비교
#        보조로 외접원·외접삼각형 대비 면적비(cv2.minEnclosingCircle / minEnclosingTriangle)를 더함
#     4. 색은 기호 픽셀의 HSV 를 교수님 tp_percep.COLORS 범위로 투표
#
#   좌표계·방위 부호는 search_buoy.py 와 같음 (우현 + deg)

import math

import numpy as np

try:
    import cv2
except ImportError:
    cv2 = None

# 교수님 TP_vrx_lite/tp_percep.py COLORS 그대로 (OpenCV HSV, H 0~179)
COLORS = {
    'red': [((0, 90, 60), (10, 255, 255)), ((170, 90, 60), (179, 255, 255))],
    'green': [((40, 60, 40), (85, 255, 255))],
    'blue': [((100, 90, 50), (130, 255, 255))],
    'yellow': [((22, 90, 90), (34, 255, 255))],
    'orange': [((11, 120, 120), (21, 255, 255))],
}
COLOR_ID = {'red': 1, 'green': 2, 'blue': 3, 'yellow': 4, 'orange': 5}
SHAPES = ('triangle', 'circle', 'square')
SHAPE_ID = {'triangle': 1, 'circle': 2, 'square': 3}

P = dict(
    white_s=40, white_v=232,   # 판: 채도 낮고 아주 밝음. 하늘(연회색 V 약 210~220)과 가름 (11-30 프레임)
    min_plate=80,              # 판 최소 넓이 [px]. 20 m 에서 약 1200 px
    aspect=(0.35, 2.0),        # 판 가로/세로 (비스듬하면 좁아짐)
    edge=2,                    # 화면 가장자리에 닿은 판은 잘린 것으로 보고 버림 [px]
    rect=96,                   # 편 판 한 변 [px]
    margin=0.10,               # 편 판 테두리 이 비율은 버림 (판 가장자리 그늘·꼭짓점 오차)
    sym_s=80,                  # 기호 픽셀: 채도 이상
    min_sym=0.02,              # 편 판 넓이 대비 기호 최소 비율
)


def _templates(n=200):
    """기준 윤곽 셋 (정삼각형·원·정사각형). 월드 기호는 막대를 쌓은 꼴이라도 Hu 모멘트는 비슷함."""
    out = {}
    c = n // 2
    r = int(n * 0.4)
    img = np.zeros((n, n), np.uint8)
    pts = np.array([[c, c - r], [c - int(r * 0.866), c + r // 2], [c + int(r * 0.866), c + r // 2]], np.int32)
    cv2.fillPoly(img, [pts], 255)
    out['triangle'] = img.copy()
    img[:] = 0
    cv2.circle(img, (c, c), r, 255, -1)
    out['circle'] = img.copy()
    img[:] = 0
    cv2.rectangle(img, (c - r, c - r), (c + r, c + r), 255, -1)
    out['square'] = img.copy()
    return {k: max(cv2.findContours(v, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0], key=cv2.contourArea)
            for k, v in out.items()}


_TPL = None


def templates():
    global _TPL
    if _TPL is None:
        _TPL = _templates()
    return _TPL


def _order(q):
    """네 점을 (왼위, 오위, 오아래, 왼아래) 차례로."""
    q = q.reshape(4, 2).astype(np.float32)
    s, d = q.sum(1), np.diff(q, axis=1).ravel()
    return np.array([q[np.argmin(s)], q[np.argmin(d)], q[np.argmax(s)], q[np.argmax(d)]], np.float32)


def plates(bgr, p=P):
    """흰 판 후보 목록: dict(quad 4x2, box (x,y,w,h), area, cnt)."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    white = ((hsv[:, :, 1] < p['white_s']) & (hsv[:, :, 2] > p['white_v'])).astype(np.uint8) * 255
    white = cv2.morphologyEx(white, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3)))
    cnts, _ = cv2.findContours(white, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    H, W = bgr.shape[:2]
    out = []
    for c in cnts:
        x, y, w, h = cv2.boundingRect(c)
        area = w * h
        if area < p['min_plate'] or not (p['aspect'][0] <= w / float(h) <= p['aspect'][1]):
            continue
        if x <= p['edge'] or y <= p['edge'] or x + w >= W - p['edge'] or y + h >= H - p['edge']:
            continue
        hull = cv2.convexHull(c)
        peri = cv2.arcLength(hull, True)
        quad = None
        for eps in (0.02, 0.04, 0.06, 0.08):
            ap = cv2.approxPolyDP(hull, eps * peri, True)
            if len(ap) == 4:
                quad = _order(ap)
                break
        if quad is None:       # 네모로 안 줄면 외접 사각형 (회전 사각형) 꼭짓점
            quad = _order(cv2.boxPoints(cv2.minAreaRect(hull)))
        # 판 안이 대부분 흰색이어야 함 (기호 구멍은 있어도 됨). 흰 벽·물보라 거르기
        if cv2.contourArea(hull) < 0.5 * area:
            continue
        out.append(dict(quad=quad, box=(x, y, w, h), area=area))
    return out


def rectify(bgr, quad, p=P):
    n = p['rect']
    dst = np.array([[0, 0], [n - 1, 0], [n - 1, n - 1], [0, n - 1]], np.float32)
    M = cv2.getPerspectiveTransform(quad, dst)
    return cv2.warpPerspective(bgr, M, (n, n))


def classify_shape(mask):
    """기호 마스크 -> (모양, 점수 dict). 점수는 작을수록 비슷함."""
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if not cnts:
        return None, {}
    c = max(cnts, key=cv2.contourArea)
    a = cv2.contourArea(c)
    if a < 10:
        return None, {}
    tpl = templates()
    hu = {k: cv2.matchShapes(c, t, cv2.CONTOURS_MATCH_I1, 0.0) for k, t in tpl.items()}
    # 외접 도형 대비 면적비: 1 에 가까울수록 그 도형
    (_, _), r = cv2.minEnclosingCircle(c)
    fill_circ = a / (math.pi * r * r + 1e-9)
    ok, tri = cv2.minEnclosingTriangle(c.astype(np.float32))
    fill_tri = a / (cv2.contourArea(tri) + 1e-9) if ok else 0.0
    (_, _), (rw, rh), _ = cv2.minAreaRect(c)
    fill_rect = a / (rw * rh + 1e-9)
    area_err = {'circle': 1.0 - fill_circ, 'triangle': 1.0 - fill_tri, 'square': 1.0 - fill_rect}
    score = {k: hu[k] + area_err[k] for k in SHAPES}
    best = min(score, key=score.get)
    return best, dict(score=score, hu=hu, fill=dict(circle=fill_circ, triangle=fill_tri, square=fill_rect))


def classify_color(hsv_pixels):
    """기호 픽셀 HSV (N,3) -> (색, 비율)."""
    if len(hsv_pixels) == 0:
        return None, 0.0
    px = hsv_pixels.reshape(-1, 1, 3).astype(np.uint8)
    frac = {}
    for name, rngs in COLORS.items():
        m = np.zeros(len(hsv_pixels), bool)
        for lo, hi in rngs:
            m |= cv2.inRange(px, np.array(lo, np.uint8), np.array(hi, np.uint8)).ravel() > 0
        frac[name] = float(m.mean())
    best = max(frac, key=frac.get)
    return (best if frac[best] >= 0.5 else None), frac[best]


def detect(bgr, K, T_base_cam=None, p=P):
    """표식 목록 (왼쪽 -> 오른쪽). dict(color, shape, bearing_deg, u, area, shape_score, color_frac, plate)."""
    out = []
    if bgr is None:
        return out
    for pl in plates(bgr, p):
        r = rectify(bgr, pl['quad'], p)
        n = r.shape[0]
        m0, m1 = int(n * p['margin']), int(n * (1 - p['margin']))
        core = r[m0:m1, m0:m1]
        hsv = cv2.cvtColor(core, cv2.COLOR_BGR2HSV)
        sym = (hsv[:, :, 1] > p['sym_s']).astype(np.uint8) * 255
        sym = cv2.morphologyEx(sym, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3)))
        if sym.mean() / 255.0 < p['min_sym']:
            continue
        # 가장 큰 덩어리만 (테두리 그늘 조각 버림)
        nlab, lab, st, _ = cv2.connectedComponentsWithStats(sym, connectivity=8)
        if nlab < 2:
            continue
        k = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))
        m = (lab == k).astype(np.uint8) * 255
        shape, info = classify_shape(m)
        color, cfrac = classify_color(hsv[lab == k])
        if shape is None or color is None:
            continue
        q = pl['quad']
        uc, vc = float(q[:, 0].mean()), float(q[:, 1].mean())
        if T_base_cam is not None:
            fx, fy, cx, cy = K[0][0], K[1][1], K[0][2], K[1][2]
            d = np.array([1.0, (cx - uc) / fx, (cy - vc) / fy])
            db = np.asarray(T_base_cam, float)[:3, :3] @ d
            brg = -math.degrees(math.atan2(db[1], db[0]))
        else:
            brg = math.degrees(math.atan2(uc - K[0][2], K[0][0]))
        out.append(dict(color=color, shape=shape, bearing_deg=brg, u=uc, area=pl['area'],
                        shape_score=info['score'][shape], scores=info['score'], color_frac=cfrac,
                        plate=pl, rect=r))
    out.sort(key=lambda o: o['u'])
    return out


BOX = {'red': (0, 0, 255), 'green': (0, 200, 0), 'blue': (255, 80, 0), 'yellow': (0, 220, 255), 'orange': (0, 140, 255)}


def draw_overlay(bgr, det, mode='OpenCV'):
    """detect 결과를 카메라 화면에 그림 (녹화·발표용, 12-15): 흰 판 윤곽 + 판정 색·모양·방위 + 누가 판정했는지.
    src 'v' = VLM 판정, 'o' 또는 없음 = OpenCV 판정. 맨 위 띠에 지금 판정 방식"""
    img = bgr.copy()
    h, w = img.shape[:2]
    cv2.rectangle(img, (0, 0), (w, 30), (0, 0, 0), -1)
    cv2.putText(img, 'classifier: %s' % mode, (8, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                (255, 0, 255) if mode.startswith('VLM') else (255, 255, 0), 1, cv2.LINE_AA)
    for d in det:
        q = np.asarray(d['plate']['quad'], np.int32).reshape(-1, 1, 2)
        src = 'VLM' if d.get('src') == 'v' else 'OpenCV'
        cv2.polylines(img, [q], True, (255, 0, 255) if src == 'VLM' else (255, 255, 0), 2, cv2.LINE_AA)
        x0, y0 = int(q[:, 0, 0].min()), int(q[:, 0, 1].min())
        y1 = int(q[:, 0, 1].max())
        lines = ['%s %s' % (d['color'].upper(), d['shape'].upper()), '%+.1f deg  [%s]' % (d['bearing_deg'], src)]
        ty = y0 - 26 if y0 > 60 else y1 + 18
        for k, t in enumerate(lines):
            cv2.putText(img, t, (x0, ty + 18 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(img, t, (x0, ty + 18 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.5, BOX.get(d['color'], (255, 255, 255)) if k == 0 else (255, 255, 255), 1, cv2.LINE_AA)
    return img
