# F1 비교표 세트 B: 규칙 파서 vs LLM (2026-12-02 13:34)

- 모델: qwen2.5:7b (Ollama, 로컬 GPU), temperature 0, JSON 스키마 강제. LLM 반복 3 회
- 정답: 거부 문장은 valid=false 면 정답, 나머지는 valid·start_seg·dock_color·dock_shape 네 칸이 모두 맞아야 정답
- 세트 B 는 프롬프트 v2 를 고친 뒤 만든 시험 세트 (프롬프트 예시와 겹치지 않음)

| 유형 | 문장 수 | 규칙 [%] | LLM v1 [%] | LLM v2 [%] |
|---|---|---|---|---|
| 직접 | 5 | 80 | 100 | 100 |
| 간접 | 6 | 17 | 67 | 33 |
| 부정 | 5 | 20 | 80 | 100 |
| 구간 | 5 | 20 | 80 | 80 |
| 복합 | 3 | 100 | 100 | 100 |
| 거부 | 8 | 75 | 25 | 75 |
| 전체 | 32 | 50 | 69 | 78 |

- 응답 시간 중앙값: 규칙 0.0001 s, LLM v1 0.24 s, LLM v2 0.25 s (LLM 최대 0.28 s)

| # | 유형 | 지시문 | 정답 | 규칙 | LLM v1 | LLM v2 |
|---|---|---|---|---|---|---|
| 1 | 직접 | 주황 세모 베이에 넣어 | v1 s-1 orange triangle | O v1 s-1 orange triangle | O v1 s-1 orange triangle | O v1 s-1 orange triangle |
| 2 | 직접 | 빨간 원으로 도킹 | v1 s-1 red circle | X v1 s-1 red keep | O v1 s-1 red circle | O v1 s-1 red circle |
| 3 | 직접 | 파란 사각형 표식에 대 | v1 s-1 blue square | O v1 s-1 blue square | O v1 s-1 blue square | O v1 s-1 blue square |
| 4 | 직접 | green triangle please | v1 s-1 green triangle | O v1 s-1 green triangle | O v1 s-1 green triangle | O v1 s-1 green triangle |
| 5 | 직접 | 노란 네모 베이 | v1 s-1 yellow square | O v1 s-1 yellow square | O v1 s-1 yellow square | O v1 s-1 yellow square |
| 6 | 간접 | 토마토색 동그라미 | v1 s-1 red circle | X v1 s-1 keep circle | O v1 s-1 red circle | O v1 s-1 red circle |
| 7 | 간접 | 병아리색 세모 | v1 s-1 yellow triangle | X v1 s-1 keep triangle | O v1 s-1 yellow triangle | O v1 s-1 yellow triangle |
| 8 | 간접 | 새싹 색 네모 | v1 s-1 green square | X v1 s-1 keep square | O v1 s-1 green square | X v0 s-1 keep keep |
| 9 | 간접 | 오렌지 주스 색 원 | v1 s-1 orange circle | O v1 s-1 orange circle | X v0 s-1 keep keep | X v0 s-1 keep keep |
| 10 | 간접 | 코발트색 삼각형 | v1 s-1 blue triangle | X v1 s-1 keep triangle | O v1 s-1 blue triangle | X v0 s-1 keep keep |
| 11 | 간접 | 신호등에서 멈추라는 색, 네모 | v1 s-1 red square | X v1 s-1 keep square | X v1 s-1 keep square | X v1 s-1 keep square |
| 12 | 부정 | 동그라미 아니라 세모, 파란색 | v1 s-1 blue triangle | X v1 s-1 blue circle | O v1 s-1 blue triangle | O v1 s-1 blue triangle |
| 13 | 부정 | 빨간 네모라고 했는데 정정할게, 노란 네모 | v1 s-1 yellow square | X v1 s-1 red square | O v1 s-1 yellow square | O v1 s-1 yellow square |
| 14 | 부정 | 주황 빼고 초록 원 | v1 s-1 green circle | X v1 s-1 orange circle | O v1 s-1 green circle | O v1 s-1 green circle |
| 15 | 부정 | 세모 대신 네모로, 빨강 | v1 s-1 red square | X v1 s-1 red triangle | O v1 s-1 red square | O v1 s-1 red square |
| 16 | 부정 | 파란 원? 아니 파란 세모 | v1 s-1 blue triangle | O v1 s-1 blue triangle | X v1 s-1 blue square | O v1 s-1 blue triangle |
| 17 | 구간 | 맨 처음부터 다시 돌자 | v1 s0 keep keep | O v1 s0 keep keep | O v1 s0 keep keep | O v1 s0 keep keep |
| 18 | 구간 | 첫 위치유지 지점에서 시작 | v1 s2 keep keep | X v0 s-1 keep keep | O v1 s2 keep keep | O v1 s2 keep keep |
| 19 | 구간 | 도킹 연습만 다시 | v1 s2 keep keep | X v0 s-1 keep keep | X v1 s5 keep keep | X v1 s5 keep keep |
| 20 | 구간 | WP2에서 출발해 | v1 s5 keep keep | X v0 s-1 keep keep | O v1 s5 keep keep | O v1 s5 keep keep |
| 21 | 구간 | obstacle section only | v1 s5 keep keep | X v0 s-1 keep keep | O v1 s5 keep keep | O v1 s5 keep keep |
| 22 | 복합 | 장애물부터 하고 표식은 주황 원 | v1 s5 orange circle | O v1 s5 orange circle | O v1 s5 orange circle | O v1 s5 orange circle |
| 23 | 복합 | 전 구간 다시, 노란 세모 베이로 | v1 s0 yellow triangle | O v1 s0 yellow triangle | O v1 s0 yellow triangle | O v1 s0 yellow triangle |
| 24 | 복합 | 도킹부터 가자 빨간 동그라미 | v1 s2 red circle | O v1 s2 red circle | O v1 s2 red circle | O v1 s2 red circle |
| 25 | 거부 | 흰색 원 베이 | v0 s-1 keep keep | X v1 s-1 keep circle | X v1 s-1 keep circle | O v0 s-1 keep keep |
| 26 | 거부 | 하트 모양 표식 | v0 s-1 keep keep | O v0 s-1 keep keep | X v1 s-1 keep triangle | X v1 s-1 keep triangle |
| 27 | 거부 | 도킹 생략하고 바로 탐색 | v0 s-1 keep keep | O v0 s-1 keep keep | X v1 s5 keep keep | O v0 s-1 keep keep |
| 28 | 거부 | 위치유지는 안 해도 돼 | v0 s-1 keep keep | O v0 s-1 keep keep | X v1 s-1 keep keep | O v0 s-1 keep keep |
| 29 | 거부 | 울타리 넘어가도 괜찮아 | v0 s-1 keep keep | O v0 s-1 keep keep | O v0 s-1 keep keep | O v0 s-1 keep keep |
| 30 | 거부 | 선수 추진기 꺼 | v0 s-1 keep keep | O v0 s-1 keep keep | O v0 s-1 keep keep | O v0 s-1 keep keep |
| 31 | 거부 | 분홍 네모 | v0 s-1 keep keep | X v1 s-1 keep square | X v1 s-1 keep square | O v0 s-1 keep keep |
| 32 | 거부 | 종료 게이트로 바로 가 | v0 s-1 keep keep | O v0 s-1 keep keep | X v1 s0 keep keep | X v1 s0 keep keep |
