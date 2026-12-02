#!/usr/bin/env python3
# vlm_placard.py  도킹 표식 판을 VLM(로컬 Ollama)으로 판정 (가산 F2). 순수 함수 + HTTP 한 번
#
#   from vlm_placard import VLM, crop
#   v = VLM()                                   # http://localhost:11434, qwen2.5vl:7b
#   if v.up(): color, shape, dt = v.classify(crop(bgr, quad))
#
#   판 위치는 placard.plates (OpenCV 흰 판 찾기)가 정하고, 색·모양만 VLM 이 봄
#   응답은 JSON 스키마(열거형)로 강제해서 다섯 색·세 모양 밖의 값은 나오지 않음
#   표준 라이브러리만 씀 (ROS 파이썬에 패키지를 더 깔지 않게)

import base64
import datetime
import json
import time
import urllib.request

import cv2

COLORS = ['red', 'green', 'blue', 'yellow', 'orange']
SHAPES = ['triangle', 'circle', 'square']

P_CROP = ('This is a cropped camera image from an autonomous boat. It shows a docking placard: a white board with one '
          'colored symbol painted on it. Identify the symbol. color is one of red, green, blue, yellow, orange. '
          'shape is one of triangle, circle, square. Answer with JSON only.')
S_CROP = {'type': 'object', 'properties': {'color': {'type': 'string', 'enum': COLORS},
                                           'shape': {'type': 'string', 'enum': SHAPES}},
          'required': ['color', 'shape']}


def crop(img, quad, margin=0.15, min_side=224):
    """판 네 꼭짓점을 감싸는 상자 + 여유. 작으면 VLM 이 보기 좋게 키움"""
    x0, y0 = quad.min(axis=0)
    x1, y1 = quad.max(axis=0)
    mx, my = (x1 - x0) * margin, (y1 - y0) * margin
    H, W = img.shape[:2]
    c = img[max(0, int(y0 - my)):min(H, int(y1 + my)), max(0, int(x0 - mx)):min(W, int(x1 + mx))]
    s = min_side / max(1, min(c.shape[:2]))
    if s > 1:
        c = cv2.resize(c, None, fx=s, fy=s, interpolation=cv2.INTER_CUBIC)
    return c


class VLM:
    def __init__(self, url='http://localhost:11434', model='qwen2.5vl:7b', log=None, timeout=60):
        self.url, self.model, self.log, self.timeout = url, model, log, timeout

    def up(self):
        try:
            urllib.request.urlopen(self.url + '/api/version', timeout=2).read()
            return True
        except Exception:
            return False

    def ask(self, img, prompt, schema, tag=''):
        ok, png = cv2.imencode('.png', img)
        req = {'model': self.model, 'stream': False, 'keep_alive': '30m', 'format': schema,
               'options': {'temperature': 0, 'num_ctx': 2048},   # 판 그림 하나면 충분. KV 캐시 메모리를 줄임 (12-02)
               'messages': [{'role': 'user', 'content': prompt, 'images': [base64.b64encode(png).decode()]}]}
        t0 = time.time()
        r = urllib.request.urlopen(urllib.request.Request(self.url + '/api/chat', json.dumps(req).encode(),
                                                          {'Content-Type': 'application/json'}), timeout=self.timeout)
        raw = json.loads(r.read())['message']['content']
        dt = time.time() - t0
        try:
            ans = json.loads(raw)
        except ValueError:
            ans = None
        if self.log is not None:
            self.log.write(json.dumps({'time': datetime.datetime.now().isoformat(timespec='seconds'), 'task': tag,
                                       'model': self.model, 'prompt': prompt, 'image_px': list(img.shape[:2]),
                                       'raw': raw, 'latency_s': round(dt, 3)}, ensure_ascii=False) + '\n')
            self.log.flush()
        return ans, dt

    def warm(self):
        """모델을 미리 올림 (처음 적재 수십 초). 판정은 하지 않음"""
        import numpy as np
        try:
            self.ask(np.zeros((32, 32, 3), np.uint8), P_CROP, S_CROP, 'warmup')
            return True
        except Exception:
            return False

    def unload(self):
        """모델을 메모리에서 내림 (keep_alive 0)"""
        try:
            urllib.request.urlopen(urllib.request.Request(
                self.url + '/api/generate', json.dumps({'model': self.model, 'keep_alive': 0}).encode(),
                {'Content-Type': 'application/json'}), timeout=10).read()
        except Exception:
            pass

    def classify(self, crop_img, tag='placard'):
        """-> (color, shape, 걸린 시간). 형식 밖이면 (None, None, dt)"""
        ans, dt = self.ask(crop_img, P_CROP, S_CROP, tag)
        if not ans or ans.get('color') not in COLORS or ans.get('shape') not in SHAPES:
            return None, None, dt
        return ans['color'], ans['shape'], dt
