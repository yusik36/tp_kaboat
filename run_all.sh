#!/usr/bin/env bash
# run_all.sh  월드와 배를 띄우고 배를 푼다
#
#   bash run_all.sh            # 가제보 창을 띄움
#   bash run_all.sh headless   # 화면 없이 서버만
#
#   끝낼 때는 이 터미널에서 Ctrl+C (stop.sh 가 함께 돎)
#   그 다음 MATLAB 에서 setup 을 실행하고 Simulink 모델을 Run
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MODE="${1:-gui}"

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-7}"
export GZ_PARTITION="${GZ_PARTITION:-hy1}"
VRX_WS="${VRX_WS:-$HOME/vrx_ws}"

# 강의 저장소(월드·배 제공물) 위치. 다르면 CAPSTONE_DIR 로 줌
CAP=""
for d in "${CAPSTONE_DIR:-}" "$HOME/Capstone-Design" "$HOME/capstone_ws/Capstone-Design"; do
  [ -n "$d" ] && [ -d "$d/1_2026-2학기_강의자료/60-텀프로젝트" ] && { CAP="$d"; break; }
done
[ -n "$CAP" ] || { echo "강의 저장소를 못 찾음. CAPSTONE_DIR=<경로> bash run_all.sh 로 지정"; exit 1; }
TP="$CAP/1_2026-2학기_강의자료/60-텀프로젝트"

# ROS setup.bash 는 정의 안 된 변수를 읽으므로 source 하는 동안만 set -u 를 끔
set +u
source /opt/ros/humble/setup.bash
source "$VRX_WS/install/setup.bash"
set -u

echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID  GZ_PARTITION=$GZ_PARTITION"
echo "강의 저장소 : $CAP"

trap 'echo; echo "끄는 중..."; bash "$HERE/stop.sh"; exit 0' INT TERM

mkdir -p "$HERE/logs"
# 가산 F4 비교 실험용 외란 월드: TP_WIND="12 4 240" bash run_all.sh  (평균풍속 m/s, 돌풍 이득, 방향 deg). 채점 때는 주지 않음
TPH="$TP/TP_haeyang"
if [ -n "${TP_WIND:-}" ]; then
  TPH="$(bash "$HERE/tools/make_wind_world.sh" "$TP" $TP_WIND | tail -1)"
  echo "외란 월드 (바람 $TP_WIND): $TPH"
fi
bash "$TPH/run_haeyang.sh" lite "$MODE" > "$HERE/logs/gazebo.log" 2>&1 &

# GPS 센서가 뜰 때까지 기다림 (최대 120 s)
for i in $(seq 1 60); do
  gz topic -l 2>/dev/null | grep -q navsat && break
  sleep 2
done
gz topic -l 2>/dev/null | grep -q navsat || { echo "가제보가 120 s 안에 안 뜸. logs/gazebo.log 확인"; bash "$HERE/stop.sh"; exit 1; }
echo "가제보 준비됨 ($((i*2)) s)"

# 배를 풂. 풀지 않으면 추력을 줘도 움직이지 않음
gz topic -t /vrx/release -m gz.msgs.Empty -p ""
echo "배를 풀었음. 띄운 뒤 오래 기다리면 배가 파랑에 밀리므로 바로 Simulink 를 Run 할 것"

# 계측: 접촉 집계 (logs/contacts.csv, /tp/contacts). 제어와 무관한 기록 전용 노드
python3 "$HERE/ros2/tp_contacts.py" --out "$HERE/logs" > "$HERE/logs/contacts.log" 2>&1 &
echo "접촉 집계 시작 (logs/contacts.csv)"

# 인지: 게이트 통로 (/tp/gate, logs/gate_node.csv). 방위·거리만 냄. 침로 지령은 Simulink (C2)
python3 "$HERE/ros2/tp_gate_node.py" --log "$HERE/logs" > "$HERE/logs/gate_node.log" 2>&1 &
echo "게이트 인지 시작 (/tp/gate)"

# 인지: 탐색 부표 세 색 (/tp/buoys, logs/search_node.csv). 방위·거리만 냄. 선회 지령은 Simulink (C2)
python3 "$HERE/ros2/tp_search_node.py" --log "$HERE/logs" > "$HERE/logs/search_node.log" 2>&1 &
echo "탐색 부표 인지 시작 (/tp/buoys)"

# 인지: 도킹 표식 색·모양 (/tp/placards, logs/dock_node.csv). 어느 베이인지는 Simulink DockIn (지정값 setup.m)
# 가산 F2: 색·모양 판정은 기본 OpenCV. GCS 의 VLM 버튼(/tp/ai_flags)으로 켬. TP_DOCK_CLS=vlm 이면 처음부터 켬(시험용)
python3 "$HERE/ros2/tp_dock_node.py" --log "$HERE/logs" --classifier "${TP_DOCK_CLS:-opencv}" > "$HERE/logs/dock_node.log" 2>&1 &
echo "도킹 표식 인지 시작 (/tp/placards)"
# 가산 F3: 음성 지령 받아쓰기. .venv-stt(faster-whisper) 가 있을 때만. GCS [음성] 버튼을 켤 때만 모델을 올림
if [ -x "$HERE/.venv-stt/bin/python" ]; then
  "$HERE/.venv-stt/bin/python" "$HERE/ros2/tp_voice_node.py" --log "$HERE/logs" > "$HERE/logs/voice_node.log" 2>&1 &
  echo "음성 받아쓰기 대기 (/tp/voice_wav -> /tp/voice_text)"
else
  echo "음성 받아쓰기 없음 (.venv-stt 없음, README 가산 F3 참고). 미션에는 영향 없음"
fi

# 장애물회피: 강의 W09 회피기를 그대로 씀 (실행 파일, 소스 없음).
#   배의 .../scan 은 라이다 높이 수평 한 줄이라 낮은 차단벽(1.2 m)·돔(1.35 m) 위로 지나감 (11-26 실측 440 칸 중 16 칸)
#   -> 점군에서 높이 0.65~3 m 띠로 만든 /tp/scan 을 회피기에 먹임 (0.65 m 는 WP2 판정 링(표시용) 을 빼려고)
#   keep-out 반경은 W09 run_ca_nodes.sh 와 같은 2.0 m (CA_MARGIN 으로 바꿈)
#   감속 거리 slow_scale_m 은 W09 기본 4.0 -> 2.5 (11-30 시간 단축: 좁은 장애물 구간에서 내내 0.5 m/s 로 기어서. Avoid 158 -> 146 s, 이격 1.47 m)
W09="$CAP/1_2026-2학기_강의자료/10-주차별-강의자료/W09_vrx_lite/bin"
python3 "$HERE/ros2/tp_scan_from_points.py" --z-min 0.65 > "$HERE/logs/scan_from_points.log" 2>&1 &
"$W09/ca_bridge" > "$HERE/logs/ca_bridge.log" 2>&1 &
"$W09/vfh_avoider" --ros-args -r /wamv/sensors/lidars/lidar_wamv_sensor/scan:=/tp/scan \
    -p robot.safety_margin_m:="${CA_MARGIN:-2.00}" -p plan.slow_scale_m:="${CA_SLOW:-2.5}" \
    > "$HERE/logs/vfh_avoider.log" 2>&1 &
echo "장애물회피 시작 (W09 vfh_avoider <- /tp/scan, keep-out ${CA_MARGIN:-2.00} m)"
echo "끝낼 때는 Ctrl+C"
wait
