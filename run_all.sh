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
bash "$TP/TP_haeyang/run_haeyang.sh" lite "$MODE" > "$HERE/logs/gazebo.log" 2>&1 &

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
echo "끝낼 때는 Ctrl+C"
wait
