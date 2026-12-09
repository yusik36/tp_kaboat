# tp_kaboat  캡스톤디자인 텀프로젝트 (KABOAT 종합임무, VRX)

월드 `haeyangnuri` 에서 임무 7구간(항로추종, 위치유지 WP1, 도킹, 탐색, 위치유지 WP2, 장애물회피, 종료)을 한 번에 연속으로 수행함.
미션 판단은 Stateflow, 유도·제어·추력배분은 Simulink, 인지는 ROS 2 파이썬.

## 현재 상태

- 0단계 골격: 실행·종료 스크립트, `setup.m`. Simulink 모델과 인지 노드는 아직 없음

## 필요한 것

| 항목 | 버전 / 위치 |
|---|---|
| WSL Ubuntu 22.04, ROS 2 Humble | `/opt/ros/humble` |
| VRX 워크스페이스 | `~/vrx_ws` (다르면 `VRX_WS=<경로>`) |
| 강의 저장소 Capstone-Design | `~/Capstone-Design` 또는 `~/capstone_ws/Capstone-Design` (다르면 `CAPSTONE_DIR=<경로>`) |
| MATLAB / Simulink / Stateflow / ROS Toolbox | Windows |

## 실행

1. WSL 터미널에서 월드와 배를 띄움 (배를 푸는 것까지 자동)

```bash
cd ~/tp_kaboat && bash run_all.sh
```

2. Windows MATLAB 에서 저장소 폴더를 열고 실행

```matlab
cd \\wsl.localhost\Ubuntu-22.04\home\<사용자>\tp_kaboat
setup
```

3. 끝낼 때는 1번 터미널에서 `Ctrl+C`. 따로 끌 때는 `bash stop.sh`

> MATLAB 은 WSL 경로의 파일 변경을 감시하지 못함 ("변경 알림 핸들을 가져올 수 없습니다" 경고).
> WSL 쪽에서 `.m` 파일을 고쳤으면 MATLAB 에서 `rehash` 를 한 번 침

## 가산 F1: LLM 임무 지시 (선택)

LLM 이 없어도 본 임무는 그대로 돎 (규칙 파서로 내려감). LLM 까지 보려면 로컬 모델을 한 번 깔아 둠

```bash
curl -fsSL https://ollama.com/install.sh | sh     # Windows 는 ollama.com 에서 설치 파일
ollama pull qwen2.5:7b
```

- 출발 전 지시: `mission_order.txt` 에 자연어로 씀 (예: "도킹은 파란 네모 베이로 해 줘", "도킹부터 시작해").
  `setup.m` 이 LLM 으로 읽어 도킹 지정 표식·시작 구간을 정함. 지시를 지우면 `setup.m` 의 `dock_target` 그대로
- 주행 중 지시: GCS 지도 아래 LLM 띠. **기본은 꺼짐**(모니터링 전용). 버튼으로 켜고 지시 -> [LLM 해석] -> 결과 확인 -> [적용].
  바꿀 수 있는 것은 도킹 지정 표식뿐이고 베이를 고른 뒤에는 반영 안 됨. 채점 주행에서는 꺼 둠 (주행 중 수동 개입은 실격 조항)
- 프롬프트-출력 로그 `logs/llm_log.jsonl`, 비교표 `docs/f1_compare_B.md` (만드는 법 `f1_eval('B', 3)`)

## 가산 F4: 위치유지 residual RL (기본 켬)

- 위치유지(HoldWP1·HoldWP2) 목표점 2 m 안에서 PID 출력에 학습 정책 보정력(북·동 각 최대 60 N)을 더함. 설치할 것 없음 (가중치 `data/f4_policy.mat` 을 Simulink 블록이 직접 계산)
- GCS [RL] 버튼으로 끄면 PID 단독. 선수 오차 5° 또는 각속도 0.1 rad/s 를 넘으면 3 s 동안 저절로 꺼짐
- 비교 실험(외란 월드): `TP_WIND="12 4 240" bash run_all.sh headless` 뒤 MATLAB `setup; run_hold_test(0); run_hold_test(1)`
- 학습·비교표·실패 분석: `docs/f4_rl.md` (다시 학습은 `rl/train_hold_td3.m`, RL 툴박스 필요)

## 환경변수

| 이름 | 값 | 까닭 |
|---|---|---|
| `ROS_DOMAIN_ID` | 7 | Simulink 와 같아야 토픽이 보임. `run_all.sh` 와 `setup.m` 이 설정함 |
| `GZ_PARTITION` | hy1 | 가제보 내부 통신 칸. 가제보를 둘 띄우면 서로 달라야 함 |

## 사용 토픽 (2026-11-25 실측)

| 용도 | 토픽 | 형식 |
|---|---|---|
| GPS | `/wamv/sensors/gps/gps/fix` | NavSatFix |
| IMU | `/wamv/sensors/imu/imu/data` | Imu |
| 오도메트리 | `/wamv/sensors/position/ground_truth_odometry` | Odometry |
| 카메라 | `/wamv/sensors/cameras/front_camera_sensor/image_raw` | Image |
| 라이다 | `/wamv/sensors/lidars/lidar_wamv_sensor/points` | PointCloud2 |
| 추진기 | `/wamv/thrusters/{left,right,bow}/thrust` | Float64 |
| 접촉 | `/vrx/contacts` | Contacts |

## 폴더

| 폴더 | 내용 |
|---|---|
| `simulink/` | 모델(`.slx`)과 생성 스크립트 |
| `ros2/` | 인지 노드 (파이썬) |
| `scripts/` | 분석·집계 스크립트 |
| `docs/` | 보고서 자료, `agent_log.md` |
| `logs/` | 실행 기록 (git 에 넣지 않음) |
