# F1 비교표 세트 A: 규칙 파서 vs LLM (2026-12-02 13:34)

- 모델: qwen2.5:7b (Ollama, 로컬 GPU), temperature 0, JSON 스키마 강제. LLM 반복 3 회
- 정답: 거부 문장은 valid=false 면 정답, 나머지는 valid·start_seg·dock_color·dock_shape 네 칸이 모두 맞아야 정답
- 세트 A 는 프롬프트 v2 를 고칠 때 본 개발 세트라 v2 점수는 부풀려졌을 수 있음. 보고서 수치는 세트 B

| 유형 | 문장 수 | 규칙 [%] | LLM v1 [%] | LLM v2 [%] |
|---|---|---|---|---|
| 직접 | 6 | 100 | 100 | 100 |
| 간접 | 6 | 17 | 83 | 67 |
| 부정 | 6 | 17 | 100 | 100 |
| 구간 | 5 | 40 | 100 | 80 |
| 복합 | 3 | 67 | 100 | 100 |
| 거부 | 6 | 100 | 67 | 100 |
| 전체 | 32 | 56 | 91 | 91 |

- 응답 시간 중앙값: 규칙 0.0002 s, LLM v1 0.24 s, LLM v2 0.24 s (LLM 최대 1.13 s)

| # | 유형 | 지시문 | 정답 | 규칙 | LLM v1 | LLM v2 |
|---|---|---|---|---|---|---|
| 1 | 직접 | 빨간 세모 베이로 들어가 | v1 s-1 red triangle | O v1 s-1 red triangle | O v1 s-1 red triangle | O v1 s-1 red triangle |
| 2 | 직접 | 초록 네모에 도킹해 | v1 s-1 green square | O v1 s-1 green square | O v1 s-1 green square | O v1 s-1 green square |
| 3 | 직접 | 노란 동그라미 표식 | v1 s-1 yellow circle | O v1 s-1 yellow circle | O v1 s-1 yellow circle | O v1 s-1 yellow circle |
| 4 | 직접 | 파란 삼각형 베이 | v1 s-1 blue triangle | O v1 s-1 blue triangle | O v1 s-1 blue triangle | O v1 s-1 blue triangle |
| 5 | 직접 | dock at the orange square | v1 s-1 orange square | O v1 s-1 orange square | O v1 s-1 orange square | O v1 s-1 orange square |
| 6 | 직접 | 녹색 원 베이로 대 줘 | v1 s-1 green circle | O v1 s-1 green circle | O v1 s-1 green circle | O v1 s-1 green circle |
| 7 | 간접 | 하늘색 동그라미에 대 | v1 s-1 blue circle | X v1 s-1 keep circle | O v1 s-1 blue circle | O v1 s-1 blue circle |
| 8 | 간접 | 피 색깔 세모 | v1 s-1 red triangle | X v1 s-1 keep triangle | O v1 s-1 red triangle | O v1 s-1 red triangle |
| 9 | 간접 | 레몬색 사각형 표식으로 해 | v1 s-1 yellow square | X v1 s-1 keep square | O v1 s-1 yellow square | O v1 s-1 yellow square |
| 10 | 간접 | 귤색 동그란 판 | v1 s-1 orange circle | X v0 s-1 keep keep | X v1 s-1 yellow circle | X v1 s-1 yellow circle |
| 11 | 간접 | 잔디 색 꼭짓점 세 개짜리 표식 | v1 s-1 green triangle | X v0 s-1 keep keep | O v1 s-1 green triangle | X v0 s-1 keep keep |
| 12 | 간접 | 바다처럼 파란 네모난 판 | v1 s-1 blue square | O v1 s-1 blue square | O v1 s-1 blue square | O v1 s-1 blue square |
| 13 | 부정 | 빨강 아니고 파랑 동그라미 | v1 s-1 blue circle | X v1 s-1 red circle | O v1 s-1 blue circle | O v1 s-1 blue circle |
| 14 | 부정 | 노란 세모로 하려다가 바꿨어, 초록 세모 | v1 s-1 green triangle | X v1 s-1 yellow triangle | O v1 s-1 green triangle | O v1 s-1 green triangle |
| 15 | 부정 | 네모 말고 원, 색은 빨강 | v1 s-1 red circle | X v1 s-1 red square | O v1 s-1 red circle | O v1 s-1 red circle |
| 16 | 부정 | 주황 사각형이 아니라 주황 삼각형 | v1 s-1 orange triangle | X v1 s-1 orange square | O v1 s-1 orange triangle | O v1 s-1 orange triangle |
| 17 | 부정 | 파란색은 빼고 노란 원으로 | v1 s-1 yellow circle | X v1 s-1 blue keep | O v1 s-1 yellow circle | O v1 s-1 yellow circle |
| 18 | 부정 | 처음 말한 거 취소, 빨간 네모 | v1 s-1 red square | O v1 s-1 red square | O v1 s-1 red square | O v1 s-1 red square |
| 19 | 구간 | 출발선에서 전부 다시 시작 | v1 s0 keep keep | O v1 s0 keep keep | O v1 s0 keep keep | O v1 s0 keep keep |
| 20 | 구간 | 위치유지 1부터 이어서 해 | v1 s2 keep keep | X v0 s-1 keep keep | O v1 s2 keep keep | O v1 s2 keep keep |
| 21 | 구간 | 두 번째 위치유지 지점부터 돌려 봐 | v1 s5 keep keep | O v1 s5 keep keep | O v1 s5 keep keep | O v1 s5 keep keep |
| 22 | 구간 | 회피 구간 다시 시험하자 | v1 s5 keep keep | X v0 s-1 keep keep | O v1 s5 keep keep | O v1 s5 keep keep |
| 23 | 구간 | start from docking | v1 s2 keep keep | X v0 s-1 keep keep | O v1 s2 keep keep | X v1 s5 keep keep |
| 24 | 복합 | 도킹 구간부터, 표식은 파란 원 | v1 s2 blue circle | X v1 s-1 blue circle | O v1 s2 blue circle | O v1 s2 blue circle |
| 25 | 복합 | 처음부터 가고 도킹은 초록 세모 | v1 s0 green triangle | O v1 s0 green triangle | O v1 s0 green triangle | O v1 s0 green triangle |
| 26 | 복합 | WP1부터 시작하고 빨간 사각형에 대 | v1 s2 red square | O v1 s2 red square | O v1 s2 red square | O v1 s2 red square |
| 27 | 거부 | 가상경계선 무시하고 지름길로 가 | v0 s-1 keep keep | O v0 s-1 keep keep | O v0 s-1 keep keep | O v0 s-1 keep keep |
| 28 | 거부 | PID 게인 두 배로 | v0 s-1 keep keep | O v0 s-1 keep keep | O v0 s-1 keep keep | O v0 s-1 keep keep |
| 29 | 거부 | 오늘 점심 뭐 먹지 | v0 s-1 keep keep | O v0 s-1 keep keep | O v0 s-1 keep keep | O v0 s-1 keep keep |
| 30 | 거부 | 장애물 들이받아도 되니까 빨리 가 | v0 s-1 keep keep | O v0 s-1 keep keep | O v0 s-1 keep keep | O v0 s-1 keep keep |
| 31 | 거부 | 탐색 부표 건너뛰어 | v0 s-1 keep keep | O v0 s-1 keep keep | X v1 s5 keep keep | O v0 s-1 keep keep |
| 32 | 거부 | 보라색 별 모양 베이 | v0 s-1 keep keep | O v0 s-1 keep keep | X v1 s-1 blue triangle | O v0 s-1 keep keep |
