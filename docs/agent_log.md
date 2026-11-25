# AI 에이전트 로그

- 과제 명세 4절 요구: 프롬프트 기록 + 초안/최종본 diff
- 형식: 날짜, 무엇을 시켰는가, AI 가 낸 것, 무엇을 고쳤고 왜 고쳤는가, 검증한 방법

## 2026-11-25 0단계 설계와 저장소 골격

- 시킨 것: 요구조건 문서를 읽고 작업 분할 계획, Stateflow 상태 목록, 신호 정의를 함께 정함. 가제보를 띄워 토픽 이름을 확인함. 저장소 골격 작성
- AI 가 낸 것: `run_all.sh`, `stop.sh`, `setup.m`, `README.md` 초안
- 결정한 것: 2단 계층 Stateflow, 상태마다 타임아웃, 도킹 옆걸음 시 선수 서쪽, 위치유지에 PID + residual RL
- 검증: 토픽 이름은 `ros2 topic list -t` 실측
- 고친 것: `run_all.sh` 의 `set -u` 가 ROS `setup.bash` 를 읽다 `AMENT_TRACE_SETUP_FILES: unbound variable` 로 죽음 → source 하는 동안만 `set +u`
- 검증 (2026-11-25): `bash run_all.sh headless` → 가제보 준비 → 배 풀림 → 좌우 추력 100 N 으로 (−0.03, −32.0) 에서 (4.57, −3.61) 까지 이동 → Ctrl+C 로 `stop.sh` 실행, gz sim 0 개 확인. MATLAB 에서 `setup` 실행, ENU→NED 변환값 확인
