# tp_kaboat  캡스톤디자인 텀프로젝트 (KABOAT 종합임무, VRX)

월드 `haeyangnuri` 에서 임무 7구간(게이트 항로추종, 위치유지 WP1, 도킹, 탐색 로이터링, 위치유지 WP2, 장애물회피, 종료)을 한 번에 연속으로 수행함.
미션 판단은 Stateflow, 유도·제어·추력배분은 Simulink, 인지는 ROS 2 파이썬.

- 결과: 전 구간 5회 반복 5/5 완주, 평균 417.1 s (B4 기준 450 s), 접촉 0, 도킹 베이 정답 5/5 (`docs/rep5_results.md`). 새 clone 에서 재현 확인
- 가산: F1 LLM 자연어 지시, F2 VLM 도킹 표식 판정, F3 음성 지령, F4 위치유지 residual RL
- 발표자료·녹화영상: [`presentation/`](presentation/) (PPT 원본은 저장소 Releases 에 첨부. 100 MB 를 넘어 git 에 못 넣음)

## 필요한 것

| 항목 | 버전 / 위치 |
|---|---|
| WSL Ubuntu 22.04, ROS 2 Humble | `/opt/ros/humble` |
| VRX 워크스페이스 | `~/vrx_ws` (다르면 `VRX_WS=<경로>`) |
| 강의 저장소 Capstone-Design | `~/Capstone-Design` 또는 `~/capstone_ws/Capstone-Design` (다르면 `CAPSTONE_DIR=<경로>`). 월드·배 모델과 W09 회피기 실행 파일을 여기서 씀 |
| MATLAB R2024b + Simulink, Stateflow, ROS Toolbox | Windows. R2025b 는 VRX 와 DDS 가 안 맞음 |
| (가산 F1·F2) Ollama + `qwen2.5:7b`, `qwen2.5vl:7b` | LLM·VLM 은 모델을 돌리는 PC 안(로컬)에서 실행하므로, 돌리려면 **본인 PC(MATLAB 이 도는 Windows)에 Ollama 를 설치**(https://ollama.com/download)하고 켜 둔 뒤 두 모델을 `ollama pull` 해야 함. 없어도 본 임무는 돎(규칙 파서·OpenCV 로 대신) |
| (가산 F3) `.venv-stt` (faster-whisper) | 없어도 본 임무는 돎 |
| (가산 F4 재학습만) Reinforcement Learning·Deep Learning Toolbox | 주행에는 필요 없음 |

## 실행

### 1. ROS 2 쪽 (WSL 터미널)

```bash
cd ~/tp_kaboat && bash run_all.sh            # 가제보 화면까지
# bash run_all.sh headless                    # 화면 없이 (카메라가 꺼져 도킹 표식을 못 봄, 시험용)
```

`run_all.sh` 가 차례로 띄우는 것

1. 가제보 월드 `TP_haeyang` + WAM-V, 배를 풂
2. `ros2/tp_contacts.py` 접촉 집계 (`logs/contacts.csv`)
3. `ros2/tp_gate_node.py` 게이트 통로 인지 -> `/tp/gate`
4. `ros2/tp_search_node.py` 탐색 부표 인지 -> `/tp/buoys`
5. `ros2/tp_dock_node.py` 도킹 표식 인지 -> `/tp/placards` (기본 OpenCV, GCS [VLM] 버튼으로 VLM)
6. `ros2/tp_voice_node.py` 음성 받아쓰기 (`.venv-stt` 가 있을 때만)
7. `ros2/tp_scan_from_points.py` 점군 -> `/tp/scan`, 강의 W09 `ca_bridge`·`vfh_avoider` 장애물회피

"배를 풀었음" 이 뜨면 바로 2번으로 넘어감 (오래 두면 배가 파랑에 밀림). 끝낼 때는 이 터미널에서 `Ctrl+C`, 따로 끌 때는 `bash stop.sh`

### 2. Simulink 쪽 (Windows MATLAB R2024b)

```matlab
cd \\wsl.localhost\Ubuntu-22.04\home\<사용자>\tp_kaboat
setup                              % 경로·파라미터(구조체 G)·ROS_DOMAIN_ID=7
open_system('simulink/tp_mission_vrx.slx')   % 모델을 연 뒤 Run (또는 out = sim('tp_mission_vrx'))
```

- 주행이 시작되면 GCS 창(위성지도 항적, 버튼, 임무 상태판, D4~D7 그래프)이 뜸
- 끝나면 `check_mission(out.log_tp)` 로 구간 순서·fail·접촉·RMS·총 시간을 확인
- 모델을 다시 만들 때는 `build_mission('vrx')`. 가제보 없이 운동모델로 돌릴 때는 `build_mission('offline')` -> `tp_mission_offline`
- MATLAB 은 WSL 경로의 파일 변경을 감시하지 못함. WSL 쪽에서 `.m` 을 고쳤으면 `rehash`

### 가산 기능 켜기

가산 기능은 채점 주행(본 임무)을 바꾸지 않게 **GCS 버튼으로 켤 때만** 동작함. RL 만 기본으로 켜져 있음

| 기능 | 준비 | 켜는 법 |
|---|---|---|
| F1 LLM 자연어 지시 | `ollama pull qwen2.5:7b` | 출발 전: `mission_order.txt` 에 씀 (예: "도킹은 파란 네모 베이로 해 줘"). 주행 중: GCS [LLM] -> 지시 입력 -> [LLM 해석] -> [적용]. 바꿀 수 있는 것은 도킹 지정 표식뿐 |
| F2 VLM 도킹 표식 판정 | `ollama pull qwen2.5vl:7b` | GCS [VLM]. 모델 적재(약 50 s) 동안은 OpenCV 판정으로 메움 |
| F3 음성 지령 | `uv venv .venv-stt && uv pip install -p .venv-stt faster-whisper` | GCS [음성] -> [말하기] (3 s 녹음). "정지", "다시 출발", "파란 네모로 도킹" |
| F4 위치유지 residual RL | 없음 (가중치 `data/f4_policy.mat`) | 기본 켬. GCS [RL] 로 끔. WP1·WP2 목표 2 m 안에서만 보정력(최대 60 N)을 더함 |

- F4 비교 실험(외란 월드): `TP_WIND="12 4 240" bash run_all.sh` 뒤 MATLAB `setup; run_hold_test(0); run_hold_test(1)`

## 환경변수

| 이름 | 값 | 까닭 |
|---|---|---|
| `ROS_DOMAIN_ID` | 7 | Simulink 와 같아야 토픽이 보임. `run_all.sh` 와 `setup.m` 이 설정함 |
| `GZ_PARTITION` | hy1 | 가제보 내부 통신 칸. 가제보를 둘 띄우면 서로 달라야 함 |

## 파일별 기능

### 최상위

| 파일 | 기능 |
|---|---|
| `run_all.sh` | 가제보·배·인지 노드·회피기를 한 번에 띄움 |
| `stop.sh` | 가제보·브리지·노드를 모두 끔 |
| `setup.m` | 경로, 임무 좌표(ENU -> NED), 제어 게인, 가산 기능 설정을 구조체 G 로 올림 |
| `mission_order.txt` | 가산 F1 출발 전 자연어 지시 (비우면 `setup.m` 의 `dock_target` 그대로) |

### `simulink/` 모델과 모델 생성 스크립트

| 파일 | 기능 |
|---|---|
| `tp_mission_vrx.slx` | 가제보에 붙는 전 구간 임무 모델 (제출 모델) |
| `tp_mission_offline.slx` | 같은 구조에 운동모델을 붙인 오프라인판 |
| `build_mission.m` | 위 두 모델을 코드로 만듦 |
| `add_mission_fsm.m` | 임무 판단 Stateflow 차트 MissionFSM (구간 0 -> 7) |
| `add_navigation.m` | GPS -> 위치, 오도메트리 -> 선수각·속도 |
| `tp_guidance.m` | 구간(mode)별 지령 생성 (LOS, 위치유지, 접안, 옆걸음 선회, 회피) |
| `tp_monitor.m` | MissionFSM 에 넣는 판정 플래그 (도달, 정지, 타임아웃 등) |
| `add_control.m` | 지령 -> 추력 FL FR FB (선수각·속도·위치 PID, 추력 배분, F4 Residual 블록) |
| `tp_residual.m` | 가산 F4 정책 신경망을 손으로 계산하는 함수, 안전 감시 |
| `add_thrusters.m` | 추력을 가제보 추진기 토픽으로 발행 |
| `add_gate_input.m`, `add_buoy_input.m`, `add_dock_input.m`, `add_avoid_input.m` | 인지 노드 토픽(`/tp/gate`, `/tp/buoys`, `/tp/placards`, W09 `/vfh/*`)을 받는 입력 부시스템 |
| `add_gcs.m` | GCS 부시스템 (태그를 모아 `scripts/tp_gcs.m` 에 넘김) |
| `add_motion_model.m` | 오프라인 운동모델 |
| `tp_layout_*.m`, `tp_pos_*.m`, `tp_lines_*.m`, `tp_line_key.m`, `tp_apply_pos.m` | 손으로 정리한 블록 배치·선 꺾임점을 빌드 때 다시 적용 |
| `build_ctrl_test.m`, `build_nav_test.m`, `build_fsm_test.m`, `tp_ctrl_test.slx`, `tp_fsm_test.slx` | Control·Navigation·FSM 을 떼어 시험하는 검증 모델 |

### `ros2/` 인지 노드 (파이썬)

계산은 순수 함수 파일, ROS 배선은 노드 파일로 나눔 (순수 함수는 가제보 없이 저장 프레임으로 시험)

| 파일 | 기능 |
|---|---|
| `gate_corridor.py` / `tp_gate_node.py` | 카메라 색 + 라이다로 초록·빨강 부표 열 사이 통로 중심을 고름 -> `/tp/gate` |
| `search_buoy.py` / `tp_search_node.py` | 탐색 부표 색·방위 인지 -> `/tp/buoys` (옆걸음 선회 잠금) |
| `placard.py` / `tp_dock_node.py` | 도킹 표식 판: 흰 판 찾기 -> 원근 펴기 -> OpenCV 모양 비교, 색 HSV -> `/tp/placards` |
| `vlm_placard.py` | 가산 F2 표식 판을 VLM(Ollama qwen2.5vl)으로 판정 |
| `tp_voice_node.py` | 가산 F3 음성 받아쓰기 (faster-whisper small) `/tp/voice_wav` -> `/tp/voice_text` |
| `tp_scan_from_points.py` | 3D 점군에서 장애물 높이 띠만 골라 LaserScan -> W09 회피기 |
| `tp_contacts.py` | 접촉(충돌) 집계 |

각 인지 노드는 발표·녹화용 디버그 영상(`/tp/gate_debug`, `/tp/buoys_debug`, `/tp/placards_debug`)도 냄 (받는 쪽이 있을 때만 그림)

### `scripts/` 실행 보조·평가

| 파일 | 기능 |
|---|---|
| `tp_gcs.m` | GCS 화면: 위성지도 항적, 가산 기능 버튼, 임무 상태판, D4~D7 그래프 |
| `tp_init.m`, `tp_stop.m` | 모델 InitFcn(토픽 확인) / StopFcn(추력 0) |
| `check_mission.m` | 전 구간 기록 평가 (구간 순서, fail, 이격, RMS, 총 시간) |
| `check_ctrl.m`, `check_nav.m`, `test_fsm.m` | 검증 모델 평가 |
| `run_gate_only.m`, `run_dock_only.m`, `run_avoid_only.m` | 구간 하나만 가제보에서 돌리는 튜닝용 |
| `run_hold_test.m`, `run_hold_test_teleport.m` | 가산 F4 위치유지 비교 실험 |
| `tp_llm_command.m`, `tp_mission_order.m`, `tp_rule_parser.m`, `f1_eval.m` | 가산 F1 LLM 해석, 출발 전 지시, 규칙 파서 기준선, 비교표 |
| `tp_voice_intent.m`, `f3_eval.m` | 가산 F3 받아 적은 말 -> 정지·재개·표식 변경, 비교표 |

### `rl/` 가산 F4 학습

| 파일 | 기능 |
|---|---|
| `train_hold_td3.m` | 위치유지 residual 정책 TD3 학습 (바람·잡음·추진기 지연 무작위) |
| `hold_plant_step.m`, `hold_episode.m`, `hold_obs.m` | 학습용 운동모델 한 주기, 한 판, 관측 6개 |
| `rl_hold_params.m`, `rl_gstruct.m` | 학습·비교 설정 |
| `eval_hold_offline.m` | 오프라인 비교표 (PID 단독 vs PID + RL) |

### `tools/` 오프라인 검증

| 파일 | 기능 |
|---|---|
| `test_gate_corridor.py`, `test_search_buoy.py`, `test_placard.py` | 저장 프레임(`data/*_frames`)으로 인지 함수 검증 |
| `grab_gate_frames.py`, `sweep_gate_node.py` | 검증용 프레임 저장, 게이트 노드 순간이동 시험 |
| `f2_vlm_eval.py` | 가산 F2 VLM vs OpenCV 비교 |
| `f3_voice_eval.py`, `f3_make_clips.ps1`, `f3_voice_set*.csv`, `f3_clips/` | 가산 F3 음성 시험 세트와 비교 |
| `make_wind_world.sh`, `hold_teleport.sh` | 가산 F4 외란 월드, 위치유지 시험 순간이동 |

### `data/`, `docs/`, `presentation/`

| 폴더 | 내용 |
|---|---|
| `data/` | 검증 프레임, F4 정책 가중치(`f4_policy.mat` 최종, `_v1`~`_v3` 실패 분석용) |
| `docs/` | 비교표(F1~F4), 5회 반복 결과, 로그 증거, Simulink 캡처, `agent_log.md`(AI 사용 기록) |
| `presentation/` | 발표자료 PDF, 시연·주행 녹화영상 |
| `logs/` | 실행 기록 (git 에 넣지 않음) |

## 사용 토픽

| 용도 | 토픽 | 형식 |
|---|---|---|
| GPS | `/wamv/sensors/gps/gps/fix` | NavSatFix |
| IMU | `/wamv/sensors/imu/imu/data` | Imu |
| 오도메트리 | `/wamv/sensors/position/ground_truth_odometry` | Odometry |
| 카메라 | `/wamv/sensors/cameras/front_camera_sensor/image_raw` | Image |
| 라이다 | `/wamv/sensors/lidars/lidar_wamv_sensor/points` | PointCloud2 |
| 추진기 | `/wamv/thrusters/{left,right,bow}/thrust` | Float64 |
| 접촉 | `/vrx/contacts` | Contacts |
