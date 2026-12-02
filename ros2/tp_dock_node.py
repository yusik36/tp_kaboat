#!/usr/bin/env python3
# tp_dock_node.py  도킹 표식 인지 노드 (배선 담당. 계산은 placard.py)
#
#   python3 ros2/tp_dock_node.py [--log logs] [--classifier opencv|vlm]
#
#   --classifier vlm (가산 F2, 12-02): 판 위치는 OpenCV 흰 판 찾기 그대로, 색·모양은 VLM(로컬 Ollama qwen2.5vl:7b)이 판정
#     VLM 은 판 하나에 0.2~0.7 s 라 따로 도는 스레드가 가장 최근 영상의 판들을 차례로 묻고, 결과를 방위로 이어 붙임
#     VLM 판정이 아직 없는 판은 내보내지 않음 (OpenCV 판정을 섞지 않음). 판정 3 s 넘게 묵으면 버림
#     Ollama 가 없으면 경고하고 opencv 로 돎 (채점자 PC 재현용). 호출은 logs/vlm_node_log.jsonl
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
from std_msgs.msg import Float64MultiArray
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
        self.create_timer(0.1, self.on_timer)
        self.csv = None
        if a.log:
            os.makedirs(a.log, exist_ok=True)
            f = open(os.path.join(a.log, 'dock_node.csv'), 'w', newline='')
            self.csv = (f, csv.writer(f))
            self.csv[1].writerow(['t', 'n', 'placards', 'dt_proc'])
        self.cls = a.classifier
        self.vlm_lab = []            # [(t, bearing_deg, color, shape)]
        self.vlm_job = None          # (bgr, det) 가장 최근 것만
        self.lock = threading.Lock()
        if self.cls == 'vlm':
            from vlm_placard import VLM
            log = open(os.path.join(a.log or '.', 'vlm_node_log.jsonl'), 'a', encoding='utf-8')
            self.vlm = VLM(log=log)
            if self.vlm.up():
                threading.Thread(target=self.vlm_loop, daemon=True).start()
            else:
                self.get_logger().warning('Ollama(localhost:11434) 연결 안 됨 -> opencv 판정으로 돎')
                self.cls = 'opencv'
        self.get_logger().info('tp_dock 시작: %s -> /tp/placards (판정 %s)' % (a.image, self.cls))

    def vlm_loop(self):
        from vlm_placard import crop
        while rclpy.ok():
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
                except Exception as e:  # noqa: BLE001  VLM 이 죽어도 노드는 계속 (그 판은 안 냄)
                    self.get_logger().warning('VLM 실패: %s' % e, throttle_duration_sec=5.0)
                    continue
                if c is not None:
                    labs.append((time.monotonic(), d['bearing_deg'], c, s))
            with self.lock:
                self.vlm_lab = labs

    def relabel(self, det):
        """OpenCV 가 찾은 판에 VLM 판정을 방위로 붙임. 판정 없는 판은 뺌"""
        now = time.monotonic()
        with self.lock:
            labs = [l for l in self.vlm_lab if now - l[0] < VLM_MAX_AGE]
        out = []
        for d in det:
            m = [l for l in labs if abs(l[1] - d['bearing_deg']) < VLM_MATCH_DEG]
            if not m:
                continue
            l = min(m, key=lambda l: abs(l[1] - d['bearing_deg']))
            d = dict(d, color=l[2], shape=l[3], shape_score=1.0)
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
        if self.cls == 'vlm':
            with self.lock:
                self.vlm_job = (bgr, list(self.det))
            self.det = self.relabel(self.det)
        self.proc_t = time.monotonic()
        if self.csv:
            s = ' | '.join('%s %s %+.1f %.2f' % (d['color'], d['shape'], d['bearing_deg'], d['shape_score'])
                           for d in self.det)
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
    ap.add_argument('--classifier', default='opencv', choices=['opencv', 'vlm'], help='색·모양 판정 (가산 F2)')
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
