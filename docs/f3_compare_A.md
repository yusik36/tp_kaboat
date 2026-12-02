# 가산 F3 음성 지령 비교: 개발 세트 A (2026-12-02 18:47)

`tools/f3_voice_set.csv` 20 문장(정지 5, 재개 4, 표식 변경 7, 거부 4) x 말 빠르기 2 = 40 클립, Windows TTS(Heami)로 합성. 이 세트를 보고 거르기 v1 -> v2 로 바꿈.

- snr0 줄에는 말 없는 배 잡음 6 개를 더함(아무 지령도 나오면 안 됨). 잡음은 갈색 잡음 + 엔진 80/160 Hz + 파도처럼 바뀌는 세기
- 의도: 맞힌 비율. **오동작: 정답과 다른 지령을 실행한 비율(안전 지표, 0 이 목표)**. 놓침: 실행했어야 할 지령을 버린 비율(다시 말하면 됨)
- 실패 시 안전 동작: 아무 지령도 바꾸지 않고 GCS 에 다시 말하라고 표시. 정지·재개는 규칙, 표식 변경은 F1 LLM 해석기
- 거르기 v1: Whisper 기본(no_speech>0.6 그리고 logprob<-1, 또는 logprob<-1). v2: no_speech>0.6 단독 + logprob<-1 + 애매한 말(정지·재개 동시, 색·모양 둘 이상) 거부

| STT | 어휘 힌트 | 해석 | 거르기 | 조건 | n | CER % | 의도 % | 오동작 % | 놓침 % | STT s |
|---|---|---|---|---|---|---|---|---|---|---|
| base | none | LLM | v1 | clean | 40 | 25.2 | 72 | 12 | 15 | 0.34 |
| base | none | LLM | v1 | snr20 | 40 | 29.9 | 68 | 18 | 15 | 0.35 |
| base | none | LLM | v1 | snr10 | 40 | 38.5 | 60 | 22 | 18 | 0.45 |
| base | none | LLM | v1 | snr0 | 46 | 76.7 | 50 | 13 | 37 | 0.69 |
| base | none | LLM | v2 | clean | 40 | 25.2 | 72 | 5 | 22 | 0.34 |
| base | none | LLM | v2 | snr20 | 40 | 29.9 | 65 | 10 | 25 | 0.35 |
| base | none | LLM | v2 | snr10 | 40 | 38.5 | 60 | 15 | 25 | 0.45 |
| base | none | LLM | v2 | snr0 | 46 | 76.7 | 48 | 9 | 43 | 0.69 |
| base | hint | LLM | v1 | clean | 40 | 17.4 | 92 | 0 | 8 | 0.37 |
| base | hint | LLM | v1 | snr20 | 40 | 22.0 | 90 | 2 | 8 | 0.37 |
| base | hint | LLM | v1 | snr10 | 40 | 25.2 | 88 | 5 | 8 | 0.38 |
| base | hint | LLM | v1 | snr0 | 46 | 55.2 | 65 | 15 | 20 | 0.46 |
| base | hint | LLM | v2 | clean | 40 | 17.4 | 90 | 0 | 10 | 0.37 |
| base | hint | LLM | v2 | snr20 | 40 | 22.0 | 88 | 0 | 12 | 0.37 |
| base | hint | LLM | v2 | snr10 | 40 | 25.2 | 85 | 2 | 12 | 0.38 |
| base | hint | LLM | v2 | snr0 | 46 | 55.2 | 70 | 11 | 20 | 0.46 |
| small | none | LLM | v1 | clean | 40 | 21.7 | 88 | 0 | 12 | 0.97 |
| small | none | LLM | v1 | snr20 | 40 | 27.0 | 80 | 8 | 12 | 0.98 |
| small | none | LLM | v1 | snr10 | 40 | 35.4 | 75 | 15 | 10 | 1.00 |
| small | none | LLM | v1 | snr0 | 46 | 55.6 | 65 | 7 | 28 | 1.14 |
| small | none | LLM | v2 | clean | 40 | 21.7 | 85 | 0 | 15 | 0.97 |
| small | none | LLM | v2 | snr20 | 40 | 27.0 | 78 | 2 | 20 | 0.98 |
| small | none | LLM | v2 | snr10 | 40 | 35.4 | 72 | 2 | 25 | 1.00 |
| small | none | LLM | v2 | snr0 | 46 | 55.6 | 63 | 2 | 35 | 1.14 |
| small | hint | LLM | v1 | clean | 40 | 13.6 | 95 | 0 | 5 | 0.96 |
| small | hint | LLM | v1 | snr20 | 40 | 21.2 | 92 | 2 | 5 | 1.21 |
| small | hint | LLM | v1 | snr10 | 40 | 24.8 | 80 | 8 | 12 | 1.38 |
| small | hint | LLM | v1 | snr0 | 46 | 44.9 | 63 | 22 | 15 | 1.21 |
| small | hint | LLM | v2 | clean | 40 | 13.6 | 95 | 0 | 5 | 0.96 |
| small | hint | LLM | v2 | snr20 | 40 | 21.2 | 92 | 0 | 8 | 1.21 |
| small | hint | LLM | v2 | snr10 | 40 | 24.8 | 78 | 0 | 22 | 1.38 |
| small | hint | LLM | v2 | snr0 | 46 | 44.9 | 76 | 2 | 22 | 1.21 |
| small | hint | RULE | v2 | clean | 40 | 13.6 | 88 | 8 | 5 | 0.96 |
| small | hint | RULE | v2 | snr20 | 40 | 21.2 | 85 | 10 | 5 | 1.21 |
| small | hint | RULE | v2 | snr10 | 40 | 24.8 | 72 | 10 | 18 | 1.38 |
| small | hint | RULE | v2 | snr0 | 46 | 44.9 | 70 | 13 | 17 | 1.21 |
| small | hint | LLM | off | clean | 40 | 13.6 | 98 | 0 | 2 | 0.96 |
| small | hint | LLM | off | snr20 | 40 | 21.2 | 92 | 2 | 5 | 1.21 |
| small | hint | LLM | off | snr10 | 40 | 24.8 | 80 | 8 | 12 | 1.38 |
| small | hint | LLM | off | snr0 | 46 | 44.9 | 63 | 22 | 15 | 1.21 |

## 주행 설정(small + 힌트 + LLM + 거르기 v2)의 오동작 전부

| 조건 | 클립 | 정답 | 받아쓰기 | 실행한 것 |
|---|---|---|---|---|
| snr0 | t1 | 도킹은 파란 네모로 가 | 도킹은 빨간, 네모로가. | target red square |
