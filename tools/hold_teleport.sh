#!/usr/bin/env bash
# hold_teleport.sh  가산 F4 위치유지 시험(scripts/run_hold_test.m) 직전: 추진기 0 -> 배를 지점으로 순간이동
#   bash tools/hold_teleport.sh [동 북 선수각deg]   (기본 WP1 유지점 -3 10 90)
#   gz 쪽 추진기 토픽에 바로 0 을 보냄 (ROS 브리지는 새 메시지만 넘기므로 Simulink 가 멈춘 동안은 마지막 값이 남음)
export GZ_PARTITION="${GZ_PARTITION:-hy1}"
source /opt/ros/humble/setup.bash >/dev/null 2>&1
source "${VRX_WS:-$HOME/vrx_ws}/install/setup.bash" >/dev/null 2>&1
E="${1:--3}"; N="${2:-10}"; Y="${3:-90}"
for t in left right bow; do gz topic -t /wamv/thrusters/$t/thrust -m gz.msgs.Double -p "data: 0"; done
G=""
for d in "${CAPSTONE_DIR:-}" "$HOME/Capstone-Design" "$HOME/capstone_ws/Capstone-Design"; do
  [ -n "$d" ] && [ -f "$d/1_2026-2학기_강의자료/60-텀프로젝트/TP_haeyang/goto.sh" ] && { G="$d/1_2026-2학기_강의자료/60-텀프로젝트/TP_haeyang/goto.sh"; break; }
done
[ -n "$G" ] || { echo "goto.sh 를 못 찾음"; exit 1; }
bash "$G" -- "$E" "$N" "$Y" >/dev/null 2>&1
sleep 1
bash "$G" -- "$E" "$N" "$Y" >/dev/null 2>&1
echo "순간이동: 동 $E 북 $N 선수각 $Y"
