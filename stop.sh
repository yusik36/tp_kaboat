#!/usr/bin/env bash
# stop.sh  가제보·브리지를 모두 끔
#   남은 gz sim 이 메모리를 계속 먹어 PC 가 멈추므로 반드시 실행
#   주의: 프로세스 이름으로 끄므로 같은 PC 의 다른 가제보도 꺼짐
CAP=""
for d in "${CAPSTONE_DIR:-}" "$HOME/Capstone-Design" "$HOME/capstone_ws/Capstone-Design"; do
  [ -n "$d" ] && [ -d "$d/1_2026-2학기_강의자료/60-텀프로젝트" ] && { CAP="$d"; break; }
done
if [ -n "$CAP" ]; then
  bash "$CAP/1_2026-2학기_강의자료/60-텀프로젝트/TP_vrx_lite/stop_vrx.sh"
fi
pkill -f "tp_contacts.py" 2>/dev/null
pkill -f "tp_gate_node.py" 2>/dev/null
pkill -f "tp_search_node.py" 2>/dev/null
pkill -f "tp_dock_node.py" 2>/dev/null
pkill -f "tp_voice_node.py" 2>/dev/null
pkill -f "tp_scan_from_points.py" 2>/dev/null
pkill -f "W09_vrx_lite/bin/(ca_bridge|vfh_avoider)" 2>/dev/null
pkill -f "gz sim" 2>/dev/null
pkill -f "parameter_bridge" 2>/dev/null
sleep 1
if pgrep -f "gz sim" >/dev/null; then
  pkill -9 -f "gz sim"; echo "gz sim 강제 종료"
fi
if pgrep -f "gz sim" >/dev/null; then echo "아직 남아 있음: pgrep -af 'gz sim'"; else echo "gz sim 0 개 확인"; fi
