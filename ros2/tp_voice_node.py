#!/usr/bin/env python3
"""가산 F3 음성 지령: 받아쓰기(STT) 노드 (12-02)

  .venv-stt/bin/python ros2/tp_voice_node.py [--model small] [--log logs]
  (run_all.sh 가 .venv-stt 가 있을 때만 띄움. 없으면 음성 버튼만 '없음' 으로 보임)

  사용자 결정: 기본은 미션 모드. GCS 의 [음성] 버튼(/tp/ai_flags 비트 2, 값 2)을 켤 때만 모델을 올림, 끄면 내림
  흐름: GCS [말하기] -> MATLAB 이 마이크로 3 s 녹음 -> logs/voice/vNNN.wav -> /tp/voice_wav (저장소 기준 상대 경로)
        -> 이 노드가 faster-whisper 로 받아 적음 -> /tp/voice_text (JSON) -> GCS 가 tp_voice_intent 로 뜻을 풀고 실행
  받는 것  /tp/ai_flags  std_msgs/Int32     /tp/voice_wav  std_msgs/String
  내는 것  /tp/voice_text std_msgs/String  {"wav", "text", "avg_logprob", "no_speech_prob", "dt"}
           /tp/voice_status std_msgs/Int32 1 Hz   0 꺼짐 / 1 준비됨 / 2 모델 적재 중 / 3 faster-whisper 없음
  어휘 힌트(initial_prompt)는 tools/f3_voice_eval.py 의 HINT 와 같음 (logs/f3_compare.md 에서 고른 설정)
"""
import argparse
import importlib.util
import json
import os
import threading
import time
import wave

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32, String

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
HINT = '정지, 멈춰, 중단, 출발, 재개, 계속. 도킹 베이: 빨간, 초록, 파란, 노란, 주황 / 세모, 동그라미, 네모, 원, 삼각형, 사각형.'
VOICE_BIT = 2


class VoiceNode(Node):
    def __init__(self, a):
        super().__init__('tp_voice')
        self.a = a
        self.on = False
        self.model = None
        self.loading = False
        self.have_fw = importlib.util.find_spec('faster_whisper') is not None
        self.jobs = []
        self.lock = threading.Lock()
        self.seq = 0
        self.create_subscription(Int32, '/tp/ai_flags', self.on_flags, 10)
        self.create_subscription(String, '/tp/voice_wav', self.on_wav, 10)
        self.pub = self.create_publisher(String, '/tp/voice_text', 10)
        self.pub_st = self.create_publisher(Int32, '/tp/voice_status', 10)
        self.create_timer(1.0, self.on_status)
        threading.Thread(target=self.loop, daemon=True).start()
        self.get_logger().info('tp_voice 시작 (모델 %s, 음성 버튼을 켜면 적재)' % a.model)

    def on_flags(self, m):
        on = bool(m.data & VOICE_BIT)
        if on != self.on:
            self.on = on
            self.get_logger().info('음성 %s (GCS)' % ('켬' if on else '끔'))

    def on_wav(self, m):
        with self.lock:
            self.jobs.append(m.data)

    def on_status(self):
        if not self.have_fw:
            st = 3
        elif not self.on:
            st = 0
        elif self.model is None:
            st = 2
        else:
            st = 1
        self.pub_st.publish(Int32(data=st))

    def loop(self):
        while rclpy.ok():
            if not self.have_fw:
                time.sleep(1.0)
                continue
            if not self.on:
                if self.model is not None:          # 끄면 메모리에서 내림
                    self.model = None
                    self.get_logger().info('STT 모델 내림')
                with self.lock:
                    self.jobs = []
                time.sleep(0.2)
                continue
            if self.model is None:
                from faster_whisper import WhisperModel
                t0 = time.time()
                self.model = WhisperModel(self.a.model, device='cpu', compute_type='int8')
                self.get_logger().info('STT 모델 적재 %.1f s' % (time.time() - t0))
            with self.lock:
                job = self.jobs.pop(0) if self.jobs else None
            if job is None:
                time.sleep(0.05)
                continue
            self.transcribe(job)

    def transcribe(self, rel):
        p = rel if os.path.isabs(rel) else os.path.join(ROOT, rel)
        self.seq += 1                               # 같은 말이 두 번 와도 GCS 가 새 결과로 알게
        out = {'seq': self.seq, 'wav': rel, 'text': '', 'avg_logprob': -9.0, 'no_speech_prob': 1.0, 'dt': 0.0}
        t0 = time.time()
        try:
            for _ in range(20):                     # Windows 쪽 쓰기가 끝날 때까지 잠깐 기다림
                if os.path.isfile(p) and os.path.getsize(p) > 44:
                    break
                time.sleep(0.1)
            with wave.open(p) as w:
                x = np.frombuffer(w.readframes(w.getnframes()), np.int16).astype(np.float32) / 32768
                sr = w.getframerate()
            if sr != 16000:                         # 간단한 선형 보간으로 16 kHz
                n = int(len(x) * 16000 / sr)
                x = np.interp(np.linspace(0, len(x) - 1, n), np.arange(len(x)), x).astype(np.float32)
            seg, _ = self.model.transcribe(x, language='ko', beam_size=5, condition_on_previous_text=False,
                                           initial_prompt=HINT)
            seg = list(seg)
            out['text'] = ''.join(s.text for s in seg).strip()
            out['avg_logprob'] = round(min((s.avg_logprob for s in seg), default=-9.0), 3)
            out['no_speech_prob'] = round(max((s.no_speech_prob for s in seg), default=1.0), 3)
        except Exception as e:  # noqa: BLE001  못 읽으면 빈 글 -> GCS 가 실패(안전 동작)로 처리
            self.get_logger().warning('받아쓰기 실패: %s' % e)
        out['dt'] = round(time.time() - t0, 2)
        self.pub.publish(String(data=json.dumps(out)))   # ASCII 로 (MATLAB ROS2 String 은 한글을 못 받음)
        self.get_logger().info('%s -> "%s" (logprob %.2f, no_speech %.2f, %.2f s)' %
                               (rel, out['text'], out['avg_logprob'], out['no_speech_prob'], out['dt']))
        if self.a.log:
            with open(os.path.join(self.a.log, 'voice_node_log.jsonl'), 'a', encoding='utf-8') as f:
                f.write(json.dumps(dict(out, time=time.strftime('%Y-%m-%dT%H:%M:%S')), ensure_ascii=False) + '\n')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--model', default='small')
    ap.add_argument('--log', default=None)
    a = ap.parse_args()
    rclpy.init()
    n = VoiceNode(a)
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
