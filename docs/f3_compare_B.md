# 가산 F3 음성 지령 비교: 검증 세트 B (2026-12-02 18:52)

세트 A 로 거르기 기준(v2)을 정한 뒤 처음 보는 문장으로 한 번만 돌림. `tools/f3_voice_set_B.csv` 20 문장 x 말 빠르기 2. 잡음 난수도 A 와 다름.

- snr0 줄에는 말 없는 배 잡음 6 개를 더함(아무 지령도 나오면 안 됨). 잡음은 갈색 잡음 + 엔진 80/160 Hz + 파도처럼 바뀌는 세기
- 의도: 맞힌 비율. **오동작: 정답과 다른 지령을 실행한 비율(안전 지표, 0 이 목표)**. 놓침: 실행했어야 할 지령을 버린 비율(다시 말하면 됨)
- 실패 시 안전 동작: 아무 지령도 바꾸지 않고 GCS 에 다시 말하라고 표시. 정지·재개는 규칙, 표식 변경은 F1 LLM 해석기
- 거르기 v1: Whisper 기본(no_speech>0.6 그리고 logprob<-1, 또는 logprob<-1). v2: no_speech>0.6 단독 + logprob<-1 + 애매한 말(정지·재개 동시, 색·모양 둘 이상) 거부

| STT | 어휘 힌트 | 해석 | 거르기 | 조건 | n | CER % | 의도 % | 오동작 % | 놓침 % | STT s |
|---|---|---|---|---|---|---|---|---|---|---|
| base | none | LLM | v1 | clean | 40 | 20.6 | 70 | 15 | 15 | 0.30 |
| base | none | LLM | v1 | snr20 | 40 | 30.8 | 58 | 20 | 22 | 0.32 |
| base | none | LLM | v1 | snr10 | 40 | 41.1 | 42 | 28 | 30 | 0.52 |
| base | none | LLM | v1 | snr0 | 46 | 69.8 | 43 | 11 | 46 | 1.07 |
| base | none | LLM | v2 | clean | 40 | 20.6 | 68 | 12 | 20 | 0.30 |
| base | none | LLM | v2 | snr20 | 40 | 30.8 | 58 | 12 | 30 | 0.32 |
| base | none | LLM | v2 | snr10 | 40 | 41.1 | 45 | 18 | 38 | 0.52 |
| base | none | LLM | v2 | snr0 | 46 | 69.8 | 43 | 4 | 52 | 1.07 |
| base | hint | LLM | v1 | clean | 40 | 18.9 | 78 | 8 | 15 | 0.31 |
| base | hint | LLM | v1 | snr20 | 40 | 19.1 | 75 | 12 | 12 | 0.33 |
| base | hint | LLM | v1 | snr10 | 40 | 36.8 | 68 | 15 | 18 | 0.47 |
| base | hint | LLM | v1 | snr0 | 46 | 64.5 | 57 | 17 | 26 | 0.61 |
| base | hint | LLM | v2 | clean | 40 | 18.9 | 78 | 8 | 15 | 0.31 |
| base | hint | LLM | v2 | snr20 | 40 | 19.1 | 75 | 12 | 12 | 0.33 |
| base | hint | LLM | v2 | snr10 | 40 | 36.8 | 70 | 10 | 20 | 0.47 |
| base | hint | LLM | v2 | snr0 | 46 | 64.5 | 59 | 9 | 33 | 0.61 |
| small | none | LLM | v1 | clean | 40 | 18.5 | 80 | 12 | 8 | 0.89 |
| small | none | LLM | v1 | snr20 | 40 | 22.6 | 72 | 20 | 8 | 1.04 |
| small | none | LLM | v1 | snr10 | 40 | 32.3 | 60 | 20 | 20 | 1.26 |
| small | none | LLM | v1 | snr0 | 46 | 65.5 | 50 | 13 | 37 | 1.42 |
| small | none | LLM | v2 | clean | 40 | 18.5 | 75 | 5 | 20 | 0.89 |
| small | none | LLM | v2 | snr20 | 40 | 22.6 | 72 | 10 | 18 | 1.04 |
| small | none | LLM | v2 | snr10 | 40 | 32.3 | 55 | 8 | 38 | 1.26 |
| small | none | LLM | v2 | snr0 | 46 | 65.5 | 46 | 9 | 46 | 1.42 |
| small | hint | LLM | v1 | clean | 40 | 13.4 | 92 | 0 | 8 | 0.93 |
| small | hint | LLM | v1 | snr20 | 40 | 10.6 | 90 | 5 | 5 | 1.01 |
| small | hint | LLM | v1 | snr10 | 40 | 27.4 | 78 | 8 | 15 | 1.36 |
| small | hint | LLM | v1 | snr0 | 46 | 50.2 | 57 | 20 | 24 | 1.24 |
| small | hint | LLM | v2 | clean | 40 | 13.4 | 90 | 0 | 10 | 0.93 |
| small | hint | LLM | v2 | snr20 | 40 | 10.6 | 88 | 0 | 12 | 1.01 |
| small | hint | LLM | v2 | snr10 | 40 | 27.4 | 75 | 2 | 22 | 1.36 |
| small | hint | LLM | v2 | snr0 | 46 | 50.2 | 61 | 4 | 35 | 1.24 |
| small | hint | RULE | v2 | clean | 40 | 13.4 | 85 | 8 | 8 | 0.93 |
| small | hint | RULE | v2 | snr20 | 40 | 10.6 | 88 | 2 | 10 | 1.01 |
| small | hint | RULE | v2 | snr10 | 40 | 27.4 | 72 | 8 | 20 | 1.36 |
| small | hint | RULE | v2 | snr0 | 46 | 50.2 | 61 | 11 | 28 | 1.24 |
| small | hint | LLM | off | clean | 40 | 13.4 | 92 | 0 | 8 | 0.93 |
| small | hint | LLM | off | snr20 | 40 | 10.6 | 92 | 5 | 2 | 1.01 |
| small | hint | LLM | off | snr10 | 40 | 27.4 | 82 | 8 | 10 | 1.36 |
| small | hint | LLM | off | snr0 | 46 | 50.2 | 57 | 22 | 22 | 1.24 |

## 주행 설정(small + 힌트 + LLM + 거르기 v2)의 오동작 전부

| 조건 | 클립 | 정답 | 받아쓰기 | 실행한 것 |
|---|---|---|---|---|
| snr10 | Bt2 | 초록 세모로 들어가자 | 초록샘으로 들어가자. | target green keep |
| snr0 | Bt2 | 초록 세모로 들어가자 | 초록색으로 들어가자. | target green keep |
| snr0 | Bt2 | 초록 세모로 들어가자 | 초록생으로 들어가자. | target green keep |
