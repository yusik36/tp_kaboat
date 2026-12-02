#!/usr/bin/env python3
"""가산 F3 음성 지령: STT 단계 시험 (WSL, .venv-stt)

  ~/tp_kaboat/.venv-stt/bin/python tools/f3_voice_eval.py [--models base small] [--set A|B] [--hints none hint]
  --set B : 검증 세트(tools/f3_voice_set_B.csv) -> logs/f3_stt_B.csv. 잡음 난수도 A 와 다르게 씀

  tools/f3_clips/<id>_r{0,3}.wav (f3_make_clips.ps1 이 TTS 로 만듦) 에 배 잡음을 섞어 조건을 나누고
  faster-whisper 로 받아 적음 -> logs/f3_stt.csv
  뜻 풀이(정지·재개·표식 변경·거부)와 표는 MATLAB scripts/f3_eval.m 이 이 csv 로 만듦 (주행 중과 같은 tp_voice_intent 사용)

  조건   clean / snr20 / snr10 / snr0 : 배 잡음(갈색 잡음 + 엔진 웅웅거림 80 Hz·160 Hz + 파도처럼 느리게 바뀌는 세기)
         noise : 말 없이 잡음만 (6 개, 세기 3 단계) -> 아무 지령도 나오면 안 됨
  힌트   none : 언어만 ko
         hint : initial_prompt 에 지령 어휘를 줌 (주행 중 기본값)
"""
import argparse
import csv
import os
import time
import wave

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
SR = 16000
HINT = '정지, 멈춰, 중단, 출발, 재개, 계속. 도킹 베이: 빨간, 초록, 파란, 노란, 주황 / 세모, 동그라미, 네모, 원, 삼각형, 사각형.'


def read_wav(p):
    with wave.open(p) as w:
        assert w.getframerate() == SR and w.getnchannels() == 1
        x = np.frombuffer(w.readframes(w.getnframes()), np.int16).astype(np.float32) / 32768
    return x


def boat_noise(n, rng):
    t = np.arange(n) / SR
    b = np.cumsum(rng.standard_normal(n))          # 갈색 잡음
    b = b - np.convolve(b, np.ones(400) / 400, 'same')
    b /= np.std(b) + 1e-9
    hum = 0.6 * np.sin(2 * np.pi * 80 * t) + 0.3 * np.sin(2 * np.pi * 160 * t + 1.0)
    swell = 1 + 0.5 * np.sin(2 * np.pi * 0.3 * t + rng.uniform(0, 6))
    z = (b + hum) * swell
    return z / np.std(z)


def mix(x, snr, rng):
    pad = np.zeros(int(0.3 * SR), np.float32)
    x = np.concatenate([pad, x, pad])
    z = boat_noise(len(x), rng)
    ps = np.mean(x[np.abs(x) > 0.01] ** 2) if np.any(np.abs(x) > 0.01) else np.mean(x ** 2)
    return (x + z * np.sqrt(ps / 10 ** (snr / 10))).astype(np.float32)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--models', nargs='+', default=['base', 'small'])
    ap.add_argument('--set', default='A')
    ap.add_argument('--hints', nargs='+', default=['none', 'hint'])
    a = ap.parse_args()
    from faster_whisper import WhisperModel

    rows = list(csv.DictReader(open(os.path.join(HERE, 'f3_voice_set.csv' if a.set == 'A' else 'f3_voice_set_B.csv'), encoding='utf-8')))
    clips = []
    for r in rows:
        for rate in (0, 3):
            clips.append((r['id'], rate, read_wav(os.path.join(HERE, 'f3_clips', '%s_r%d.wav' % (r['id'], rate)))))
    conds = [('clean', None), ('snr20', 20), ('snr10', 10), ('snr0', 0)]

    os.makedirs(os.path.join(ROOT, 'logs'), exist_ok=True)
    f = open(os.path.join(ROOT, 'logs', 'f3_stt.csv' if a.set == 'A' else 'f3_stt_B.csv'), 'w', encoding='utf-8', newline='')
    W = csv.writer(f)
    W.writerow(['model', 'hint', 'cond', 'id', 'rate', 'text', 'avg_logprob', 'no_speech_prob', 'dt'])
    for m in a.models:
        t0 = time.time()
        model = WhisperModel(m, device='cpu', compute_type='int8')
        print('%s 적재 %.1f s' % (m, time.time() - t0), flush=True)
        for hint in a.hints:
            for cname, snr in conds:
                rng = np.random.default_rng(7 if a.set == 'A' else 11)
                items = [(cid, rate, x if snr is None else mix(x, snr, rng)) for cid, rate, x in clips]
                if cname == 'snr0':                      # 말 없는 잡음 (세기 3 단계 x 2)
                    for i, g in enumerate((0.02, 0.1, 0.3) * 2):
                        items.append(('n%d' % (i + 1), 0, (g * boat_noise(2 * SR, rng)).astype(np.float32)))
                ok = 0
                for cid, rate, x in items:
                    t1 = time.time()
                    seg, _ = model.transcribe(x, language='ko', beam_size=5, condition_on_previous_text=False,
                                              initial_prompt=HINT if hint == 'hint' else None)
                    seg = list(seg)
                    txt = ''.join(s.text for s in seg).strip()
                    lp = min((s.avg_logprob for s in seg), default=-9.0)
                    ns = max((s.no_speech_prob for s in seg), default=1.0)
                    W.writerow([m, hint, 'noise' if cid.startswith('n') else cname, cid, rate, txt,
                                '%.3f' % lp, '%.3f' % ns, '%.2f' % (time.time() - t1)])
                    ok += 1
                f.flush()
                print('  %s %s %s: %d' % (m, hint, cname, ok), flush=True)
        del model
    f.close()
    print('-> logs/f3_stt%s.csv' % ('' if a.set == 'A' else '_B'))


if __name__ == '__main__':
    main()
