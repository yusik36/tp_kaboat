#!/usr/bin/env python3
# f2_vlm_eval.py  가산 F2 비교표: 도킹 표식·탐색 부표를 VLM 과 OpenCV 규칙 판정으로 각각 판정해 정답과 대조 (가제보 없이)
#
#   python3 tools/f2_vlm_eval.py [--model qwen2.5vl:7b] [--url http://localhost:11434] [--out logs]
#
#   과제
#     A1  도킹 표식 판 잘라낸 그림 -> 색·모양          실제 프레임(data/dock_frames)에서 찾은 판
#     A2  같은 판, 기호 색을 다섯 색으로 바꿔 칠함       월드에 색·모양 조합이 셋뿐이라 색 판정을 따로 보려고
#     A3  화면 전체 -> 왼쪽부터 보이는 표식 목록         VLM 만 (판 찾기까지 VLM 이 함). 정답은 그 자리에서 온전히 보이는 판
#     B   탐색 프레임(data/search_frames) -> 화면 가운데에 가장 가까운 부표 색 (B1 프롬프트 v1, B2 v2)
#   정답 출처
#     A: 판 방위를 goto 자세로 월드 동 좌표로 바꿔 가장 가까운 베이의 실제 표식 (tools/test_placard.py 와 같음)
#     B: 선회 자세 프레임(o_<색>_<각>)과 정면 프레임(s_red, s_grn, s_ylw)의 파일 이름 색
#   주의: A1·A2 의 판 위치는 OpenCV 판 찾기(흰 판)가 정함 -> 두 방법은 "분류"만 비교. 판 찾기까지 보는 것은 A3
#   결과: <out>/f2_compare.md, 모든 VLM 호출은 <out>/vlm_log.jsonl

import argparse
import datetime
import glob
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, 'ros2'))
sys.path.insert(0, HERE)
import placard as pc       # noqa: E402
from vlm_placard import VLM, crop, P_CROP, S_CROP   # noqa: E402  (노드와 같은 판정 코드)
import search_buoy as sb   # noqa: E402
from test_placard import TRUTH, EXPECT, PAINT, world_east   # noqa: E402
from test_search_buoy import want_of                         # noqa: E402

P_FRAME = ('This is a camera image from an autonomous boat approaching a dock. Docking placards are white boards, '
           'each with one colored symbol (color: red, green, blue, yellow or orange; shape: triangle, circle or square). '
           'List every placard whose white board is fully visible in the image, ordered from left to right. '
           'Ignore placards cut off by the image border. Answer with JSON only.')
P_BUOY = ('This is a camera image from an autonomous boat on the water. Round floating buoys may be visible; their colors '
          'can be red, green or yellow. What is the color of the buoy closest to the horizontal center of the image? '
          'If no buoy is visible answer none. Answer with JSON only.')

# B v2 (12-02): v1 은 부표를 'round' 로 묘사했는데 실제 탐색 부표는 세운 원기둥 -> 배경의 작은 초록 공을 골랐음.
#   v1 결과를 보고 고친 것이라 비교표에 v1·v2 를 같이 적음 (B1, B2)
P_BUOY2 = ('This is a camera image from an autonomous boat on the water. The search buoys are large upright cylinders '
           'standing in the water, colored red, green or yellow. Ignore small round balls, white floats and other objects. '
           'What is the color of the cylinder buoy closest to the horizontal center of the image? '
           'If no cylinder buoy is visible answer none. Answer with JSON only.')

S_FRAME = {'type': 'object', 'properties': {'placards': {'type': 'array', 'items': S_CROP}}, 'required': ['placards']}
S_BUOY = {'type': 'object', 'properties': {'color': {'type': 'string', 'enum': ['red', 'green', 'yellow', 'none']}},
          'required': ['color']}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--model', default='qwen2.5vl:7b')
    ap.add_argument('--url', default='http://localhost:11434')
    ap.add_argument('--out', default=os.path.join(ROOT, 'logs'))
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    log = open(os.path.join(a.out, 'vlm_log.jsonl'), 'a', encoding='utf-8')
    vlm = VLM(a.url, a.model, log, timeout=300)
    vlm.ask(np.zeros((32, 32, 3), np.uint8), 'Say ok as JSON {"color":"none"}', S_BUOY, 'warmup')   # 모델 적재

    rows = []          # (task, item, truth, cv, vlm, cv_ok, vlm_ok, dt)
    dock = sorted(glob.glob(os.path.join(ROOT, 'data', 'dock_frames', '*.npz')))

    # A1 실제 판 + A3 화면 전체
    for f in dock:
        name = os.path.splitext(os.path.basename(f))[0]
        z = np.load(f, allow_pickle=True)
        img = z['img']
        for d in pc.detect(img, z['K'], z['T_base_cam']):
            e = world_east(z['truth_enu'], d['bearing_deg'])
            if e is None:
                continue
            bay = min(TRUTH, key=lambda x: abs(x - e))
            if abs(bay - e) > 2.5:
                continue
            tr = TRUTH[bay]
            ans, dt = vlm.ask(crop(img, d['plate']['quad']), P_CROP, S_CROP, 'A1 ' + name)
            vg = (ans['color'], ans['shape']) if ans else ('?', '?')
            rows.append(('A1', '%s bay%+.1f' % (name, bay), tr, (d['color'], d['shape']), vg,
                         (d['color'], d['shape']) == tr, vg == tr, dt))
        need = [TRUTH[b] for b in sorted(EXPECT.get(name, [-8.6, 0.0, 8.6]))]   # 서 -> 동 = 화면 왼쪽 -> 오른쪽
        ans, dt = vlm.ask(img, P_FRAME, S_FRAME, 'A3 ' + name)
        got = [(p['color'], p['shape']) for p in (ans or {}).get('placards', [])]
        rows.append(('A3', name, need, None, got, None, got == need, dt))

    # A2 합성 색 (WP1 자리, 판 셋)
    z = np.load(os.path.join(ROOT, 'data', 'dock_frames', 'd_wp1.npz'), allow_pickle=True)
    hsv = cv2.cvtColor(z['img'], cv2.COLOR_BGR2HSV)
    base = pc.detect(z['img'], z['K'], z['T_base_cam'])
    for col, bgr in PAINT.items():
        img = z['img'].copy()
        for d in base:
            x, y, w, h = d['plate']['box']
            m = hsv[y:y + h, x:x + w][:, :, 1] > pc.P['sym_s']
            img[y:y + h, x:x + w][m] = bgr
        det = pc.detect(img, z['K'], z['T_base_cam'])
        for d0 in base:
            tr = (col, d0['shape'])
            dd = min(det, key=lambda d: abs(d['bearing_deg'] - d0['bearing_deg'])) if det else None
            cvg = (dd['color'], dd['shape']) if dd is not None and abs(dd['bearing_deg'] - d0['bearing_deg']) < 2 else ('-', '-')
            ans, dt = vlm.ask(crop(img, d0['plate']['quad']), P_CROP, S_CROP, 'A2 %s %s' % (col, d0['shape']))
            vg = (ans['color'], ans['shape']) if ans else ('?', '?')
            rows.append(('A2', '%s %s' % (col, d0['shape']), tr, cvg, vg, cvg == tr, vg == tr, dt))

    # B 탐색 부표: 화면 가운데에 가장 가까운 부표
    for f in sorted(glob.glob(os.path.join(ROOT, 'data', 'search_frames', '*.npz'))):
        name = os.path.splitext(os.path.basename(f))[0]
        if not (name.startswith('o_') or name in ('s_red', 's_grn', 's_ylw')):
            continue
        tr = want_of(name)
        z = np.load(f, allow_pickle=True)
        xyz = z['xyz']
        xyz = xyz[np.isfinite(xyz).all(axis=1)]
        T = z['T_base_lidar']
        res = sb.detect((T[:3, :3] @ xyz.T).T + T[:3, 3], z['img'], z['K'], z['T_base_cam'])
        seen = [(abs(r['bearing_deg']), c) for c, r in res.items() if r is not None]
        cvg = min(seen)[1] if seen else 'none'
        for tag, pr in (('B1', P_BUOY), ('B2', P_BUOY2)):
            ans, dt = vlm.ask(z['img'], pr, S_BUOY, tag + ' ' + name)
            vg = ans['color'] if ans else '?'
            rows.append((tag, name, tr, cvg, vg, cvg == tr, vg == tr, dt))
    log.close()

    # 표
    tasks = [('A1', '도킹 표식 판 (실제 프레임)'), ('A2', '도킹 표식 판 (기호 색 바꿔 칠함)'),
             ('A3', '화면 전체에서 표식 목록 (판 찾기 포함)'), ('B1', '탐색 부표 색 (화면 가운데), 프롬프트 v1'),
             ('B2', '탐색 부표 색 (화면 가운데), 프롬프트 v2: 원기둥으로 바로잡음')]
    now = datetime.datetime.now().strftime('%Y-%m-%d %H:%M')
    L = ['# F2 비교표: OpenCV 규칙 판정 vs VLM (%s)' % now, '',
         '- VLM: %s (Ollama, 로컬 GPU), temperature 0, JSON 스키마 강제 (값은 열거형 안에서만)' % a.model,
         '- OpenCV: ros2/placard.py (흰 판 -> 원근 펴기 -> Hu 모멘트·면적비, 색 다섯 투표), ros2/search_buoy.py (HSV 덩어리 + 라이다)',
         '- A1·A2 의 판 위치는 OpenCV 판 찾기가 정함 -> 분류만 비교. A3 는 VLM 이 판 찾기까지 함 (OpenCV 쪽 대응 결과는 tools/test_placard.py: 10/10 프레임, 오분류 0)',
         '', '| 과제 | 수 | OpenCV 정확도 [%] | VLM 정확도 [%] | VLM 응답 중앙값 [s] |', '|---|---|---|---|---|']
    for t, desc in tasks:
        R = [r for r in rows if r[0] == t]
        if not R:
            continue
        cv_acc = '-' if t == 'A3' else '%.0f' % (100.0 * sum(r[5] for r in R) / len(R))
        L.append('| %s %s | %d | %s | %.0f | %.2f |' % (t, desc, len(R), cv_acc, 100.0 * sum(r[6] for r in R) / len(R),
                                                     float(np.median([r[7] for r in R]))))
    L += ['', '| 과제 | 항목 | 정답 | OpenCV | VLM |', '|---|---|---|---|---|']
    fmt = lambda v: ' '.join(v) if isinstance(v, tuple) else ('; '.join(' '.join(x) for x in v) if isinstance(v, list) else str(v))
    mk = lambda ok: '' if ok is None else ('O ' if ok else 'X ')
    for r in rows:
        L.append('| %s | %s | %s | %s%s | %s%s |' % (r[0], r[1], fmt(r[2]), mk(r[5]), fmt(r[3]) if r[3] is not None else '-',
                                                   mk(r[6]), fmt(r[4])))
    open(os.path.join(a.out, 'f2_compare.md'), 'w', encoding='utf-8').write('\n'.join(L) + '\n')
    print('\n'.join(L[:14]))
    return 0


if __name__ == '__main__':
    sys.exit(main())
