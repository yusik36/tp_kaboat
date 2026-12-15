#!/usr/bin/env python3
# tp_dock_node.py  도킹 표식 인지 노드 (배선 담당. 계산은 placard.py)
#
#   python3 ros2/tp_dock_node.py [--log logs] [--classifier opencv|vlm]
#
#   가산 F2 VLM 판정 (12-02, 사용자 결정: 기본은 OpenCV, GCS 버튼으로 켤 때만 VLM)
#     /tp/ai_flags (std_msgs/Int32, GCS 가 냄) bit0 = 1 이면 색·모양을 VLM(로컬 Ollama qwen2.5vl:7b)이 판정
#     판 위치는 늘 OpenCV 흰 판 찾기. VLM 은 판 하나에 0.2~0.7 s 라 따로 도는 스레드가 가장 최근 영상의 판들을 묻고
#     결과를 방위(4° 안)로 이어 붙임. VLM 판정이 아직 없는 판(켠 직후 모델 적재 약 50 s 동안 등)은 OpenCV 판정으로 메움
#     -> logs/dock_node.csv 에 판마다 src v(VLM)/o(OpenCV). 판정이 3 s 넘게 묵으면 버림
#     끄면 VLM 을 메모리에서 내림 (가제보 + MATLAB + VLM 이 겹치면 PC 메모리가 모자람, 12-02)
#     --classifier vlm 은 GCS 없이 처음부터 켬 (시험용)
#   내는 것 (추가)  /tp/ai_status  std_msgs/Int32, 1 Hz   0 꺼짐 / 1 VLM 판정 중 / 2 켰지만 아직 판정 없음(모델 적재 등) / 3 Ollama 없음
#   호출 로그: logs/vlm_node_log.jsonl
#   /tp/placards_debug  sensor_msgs/Image  카메라 + 판 윤곽·판정·판정 출처 VLM/OpenCV (녹화·발표용, 받는 쪽이 있을 때만, 12-15)
#
#   받는 것   전방 카메라 영상·camera_info, TF(카메라 장착 자세)
#   내는 것   /tp/placards  std_msgs/Float64MultiArray, 10 Hz 고정
#               [0] seq   [1] age (마지막 처리한 영상 뒤 지난 시간 [s])   [2] n (찾은 표식 수, 최대 3)
#               [3 + 4i ...] 왼쪽부터 i 번째 표식마다  color_id, shape_id, bearing_deg(우현 +), shape_score
#                 color_id 1 빨강 2 초록 3 파랑 4 노랑 5 주황 / shape_id 1 삼각형 2 원형 3 네모
#             어느 표식이 지정 표식인지, 어느 베이인지는 Simulink DockIn 이 정함 (지정값은 setup.m)
#
#   tp_gate_node.py 의 원칙을 따름: 침묵하지 않음, 낡은 영상(0.3 s 넘음)이면 n = 0

import argparse
import csv
import os
import sys
import threading
import time

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import Float64MultiArray, Int32
from cv_bridge import CvBridge
import tf2_ros

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import placard as pc  # noqa: E402
from tp_gate_node import tf_matrix, BASE, QOS  # noqa: E402

IMG_MAX_AGE = 0.3
NMAX = 3
VLM_MATCH_DEG = 4.0     # VLM 판정을 지금 판에 이어 붙이는 방위 차 [deg]
VLM_MAX_AGE = 3.0       # 이보다 오래된 VLM 판정은 버림 [s]


class DockNode(Node):
    def __init__(self, a):
        super().__init__('tp_dock')
        self.br = CvBridge()
        self.img = None
        self.img_t = 0.0
        self.K = None
        self.T_bc = None
        self.det = []
        self.proc_t = 0.0
        self.seq = 0
        self.buf = tf2_ros.Buffer()
        self.tfl = tf2_ros.TransformListener(self.buf, self)
        self.create_subscription(Image, a.image, self.on_img, QOS)
        self.create_subscription(CameraInfo, a.info, self.on_info, QOS)
        self.pub = self.create_publisher(Float64MultiArray, '/tp/placards', 10)
        self.dbg = self.create_publisher(Image, '/tp/placards_debug', 1)
        self.create_timer(0.1, self.on_timer)
        self.csv = None
        if a.log:
            os.makedirs(a.log, exist_ok=True)
            f = open(os.path.join(a.log, 'dock_node.csv'), 'w', newline='')
            self.csv = (f, csv.writer(f))
            self.csv[1].writerow(['t', 'n', 'placards (색 모양 방위 점수 src: o OpenCV / v VLM)', 'dt_proc'])
        self.vlm_on = a.classifier == 'vlm'   # GCS /tp/ai_flags bit0 로 바뀜
        self.vlm = None
        self.vlm_ok = None                    # None 아직 모름 / True Ollama 있음 / False 없음
        self.vlm_lab = []                     # [(t, bearing_deg, color, shape)]
        self.vlm_job = None                   # (bgr, det) 가장 최근 것만
        self.lock = threading.Lock()
        self.logdir = a.log or '.'
        self.create_subscription(Int32, '/tp/ai_flags', self.on_flags, 10)
        self.pub_st = self.create_publisher(Int32, '/tp/ai_status', 10)
        self.create_timer(1.0, self.on_status)
        threading.Thread(target=self.vlm_loop, daemon=True).start()
        self.get_logger().info('tp_dock 시작: %s -> /tp/placards (VLM %s)' % (a.image, '켬' if self.vlm_on else '꺼짐'))

    def on_flags(self, m):
        on = bool(m.data & 1)
        if on != self.vlm_on:
            self.vlm_on = on
            self.get_logger().info('VLM 판정 %s (GCS)' % ('켬' if on else '끔'))

    def on_status(self):
        if not self.vlm_on:
            st = 0
        elif self.vlm_ok is False:
            st = 3
        else:
            with self.lock:
                fresh = any(time.monotonic() - l[0] < VLM_MAX_AGE for l in self.vlm_lab)
            st = 1 if fresh else 2
        self.pub_st.publish(Int32(data=st))

    def vlm_loop(self):
        from vlm_placard import VLM, crop
        loaded = False
        while rclpy.ok():
            if not self.vlm_on:
                if loaded:                       # 끄면 메모리에서 내림
                    self.vlm.unload()
                    loaded = False
                with self.lock:
                    self.vlm_lab, self.vlm_job = [], None
                time.sleep(0.2)
                continue
            if self.vlm is None:
                log = open(os.path.join(self.logdir, 'vlm_node_log.jsonl'), 'a', encoding='utf-8')
                self.vlm = VLM(log=log, timeout=120)
            if not self.vlm_ok:
                self.vlm_ok = self.vlm.up()
                if not self.vlm_ok:
                    self.get_logger().warning('Ollama(localhost:11434) 연결 안 됨 -> OpenCV 판정 그대로',
                                              throttle_duration_sec=10.0)
                    time.sleep(2.0)
                    continue
            if not loaded:                       # 켜자마자 모델을 올려 둠 -> 도킹 전에 VLM 판정이 준비되게
                t0 = time.monotonic()
                loaded = self.vlm.warm()
                self.get_logger().info('VLM 적재 %s (%.1f s)' % ('끝' if loaded else '실패', time.monotonic() - t0))
                continue
            with self.lock:
                job, self.vlm_job = self.vlm_job, None
            if job is None:
                time.sleep(0.05)
                continue
            bgr, det = job
            labs = []
            for d in det:
                try:
                    c, s, dt = self.vlm.classify(crop(bgr, d['plate']['quad']), 'node %+.1f' % d['bearing_deg'])
                    loaded = True
                except Exception as e:  # noqa: BLE001  VLM 이 죽어도 노드는 계속 (그 판은 OpenCV 판정)
                    self.get_logger().warning('VLM 실패: %s' % e, throttle_duration_sec=5.0)
                    continue
                if c is not None:
                    labs.append((time.monotonic(), d['bearing_deg'], c, s))
            with self.lock:
                if self.vlm_on:
                    self.vlm_lab = labs

    def relabel(self, det):
        """OpenCV 가 찾은 판에 VLM 판정을 방위로 붙임. 판정 없는 판은 OpenCV 판정 그대로 (src 로 구분)"""
        now = time.monotonic()
        with self.lock:
            labs = [l for l in self.vlm_lab if now - l[0] < VLM_MAX_AGE]
        out = []
        for d in det:
            m = [l for l in labs if abs(l[1] - d['bearing_deg']) < VLM_MATCH_DEG]
            if m:
                l = min(m, key=lambda l: abs(l[1] - d['bearing_deg']))
                d = dict(d, color=l[2], shape=l[3], shape_score=1.0, src='v')
            else:
                d = dict(d, src='o')
            out.append(d)
        return out

    def on_img(self, m):
        self.img = m
        self.img_t = time.monotonic()

    def on_info(self, m):
        self.K = np.array(m.k, float).reshape(3, 3)

    def process(self):
        if self.img is None or self.K is None or time.monotonic() - self.img_t > IMG_MAX_AGE:
            self.det = []
            return
        if self.T_bc is None:
            try:
                self.T_bc = tf_matrix(self.buf.lookup_transform(BASE, self.img.header.frame_id, rclpy.time.Time()))
            except Exception:
                return
        t0 = time.monotonic()
        bgr = self.br.imgmsg_to_cv2(self.img, desired_encoding='bgr8')
        self.det = pc.detect(bgr, self.K, self.T_bc)
        if self.vlm_on:
            with self.lock:
                self.vlm_job = (bgr, list(self.det))
            self.det = self.relabel(self.det)
        self.proc_t = time.monotonic()
        if self.dbg.get_subscription_count() > 0:
            mode = 'OpenCV'
            if self.vlm_on:
                mode = 'VLM qwen2.5vl:7b' if any(d.get('src') == 'v' for d in self.det) else 'VLM (loading, OpenCV fill-in)'
            self.dbg.publish(self.br.cv2_to_imgmsg(pc.draw_overlay(bgr, self.det, mode), encoding='bgr8'))
        if self.csv:
            s = ' | '.join('%s %s %+.1f %.2f %s' % (d['color'], d['shape'], d['bearing_deg'], d['shape_score'],
                                                    d.get('src', 'o')) for d in self.det)
            self.csv[1].writerow(['%.3f' % self.proc_t, len(self.det), s, '%.3f' % (self.proc_t - t0)])
            self.csv[0].flush()

    def on_timer(self):
        self.process()
        age = time.monotonic() - self.proc_t if self.proc_t else 99.0
        det = self.det[:NMAX] if age < IMG_MAX_AGE + 0.2 else []
        self.seq += 1
        d = [float(self.seq), float(min(age, 99.0)), float(len(det))]
        for i in range(NMAX):
            if i < len(det):
                p = det[i]
                d += [float(pc.COLOR_ID[p['color']]), float(pc.SHAPE_ID[p['shape']]),
                      float(p['bearing_deg']), float(p['shape_score'])]
            else:
                d += [0.0, 0.0, 0.0, 0.0]
        msg = Float64MultiArray()
        msg.data = d
        self.pub.publish(msg)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--image', default='/wamv/sensors/cameras/front_camera_sensor/image_raw')
    ap.add_argument('--info', default='/wamv/sensors/cameras/front_camera_sensor/camera_info')
    ap.add_argument('--log', default=None, help='dock_node.csv 를 쓸 폴더')
    ap.add_argument('--classifier', default='opencv', choices=['opencv', 'vlm'], help='처음 판정 방식 (가산 F2). 주행 중에는 GCS /tp/ai_flags 가 바꿈')
    a = ap.parse_args()
    rclpy.init()
    node = DockNode(a)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
