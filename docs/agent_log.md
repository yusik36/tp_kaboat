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

## 2026-11-25 1단계 뼈대: 가제보 첫 전 구간 연속 주행
- Nav(TP_manual), Control(W06_8_ned), LOS·LoiterVF·BerthRef(W08) 를 옮기고 MissionFSM·Monitor·goto·옆걸음 램프를 새로 씀
- 오프라인 첫 주행에서 부표 충돌 셋(WP1·WP2 부표 위에서 유지, 노랑 가로지름, 도크 서쪽 모서리) → 유지점을 부표 옆으로, 선회 출구 조건, 도크 경유점으로 고침
- 가제보 1회: seg 0→7 완주, fail 0, 552.9 s, 선체-장애물 최소 이격 0.84 m(근사 계산), 옆걸음 최대 자세오차 1.98°·|u| 0.046·v RMS 0.035
- 아직 /vrx/contacts 로 접촉을 직접 세지 않았음. 그림: docs/2026-11-25_first_full_run_vrx.png

## 2026-11-25 2a 계측: GCS·접촉 집계
- tp_gcs.m: 강의 TP_gcs.m 에서 조종 버튼·키 입력을 빼고(규정 4.2(12) 모니터링 전용) 임무 상태판(D3)과 지령 대 실제 그래프 넷(D4~D7)을 넣음
- ros2/tp_contacts.py: /vrx/contacts 를 BEST_EFFORT 로 한 번만 구독(강의 rec_gazebo.py 는 두 번 구독해 중복 위험), 같은 상대 1 s 안은 같은 회차
- 검증: 가제보 2회 주행 접촉 0, 559.2 s, fail 0. 일부러 WP1 부표에 밀어 넣어 접촉이 세어지는 것 확인(wp1_buoy::link::collision)
