#!/usr/bin/env bash
# make_wind_world.sh  가산 F4 비교용 외란 월드: 해양누리 월드 복사본에 VRX 바람 플러그인(USVWind)을 넣음
#
#   bash tools/make_wind_world.sh <TP 폴더> [평균풍속 m/s] [돌풍 이득] [방향 deg]
#   -> 마지막 줄에 run_haeyang.sh 가 든 폴더 경로를 찍음 (run_all.sh 가 TP_WIND 로 부름)
#
#   강의 저장소는 건드리지 않음. ~/capstone_ws/tp_wind/ 아래에 같은 상대 경로 구조를 만들고
#   haeyangnuri.sdf 만 바꾼 복사본, 나머지는 심볼릭 링크 (run_haeyang.sh 가 ../TP_vrx_lite, ../../10-주차별-강의자료 를 씀)
#   방향은 USVWind 규약: ENU 에서 x(동) 축부터 반시계, 바람이 불어 가는 쪽. 240 = 남서쪽으로 붊 (VRX stationkeeping 값)
#   계수 coeff_vector 0.5 0.5 0.33, 돌풍 시정수 2 s 는 VRX stationkeeping 월드 값. rl/rl_hold_params.m 의 wind_c 와 같음
set -eu
TP="$1"; VW="${2:-12}"; K="${3:-4}"; DIR="${4:-240}"
L="$HOME/capstone_ws/tp_wind/L"
rm -rf "$HOME/capstone_ws/tp_wind"
mkdir -p "$L/60/TP_haeyang"
ln -s "$(cd "$TP/TP_vrx_lite" && pwd)" "$L/60/TP_vrx_lite"
ln -s "$(cd "$TP/../10-주차별-강의자료" && pwd)" "$L/10-주차별-강의자료"
for f in "$TP/TP_haeyang"/*; do
  b="$(basename "$f")"
  [ "$b" = haeyangnuri.sdf ] && continue
  ln -s "$f" "$L/60/TP_haeyang/$b"
done
PLUG="    <!-- tp_kaboat F4 외란 월드: VRX USVWind (평균 ${VW} m/s, 돌풍 이득 ${K}, 방향 ${DIR} deg) -->
    <plugin filename=\"libUSVWind.so\" name=\"vrx::USVWind\">
      <wind_obj>
        <name>wamv</name>
        <link_name>wamv/base_link</link_name>
        <coeff_vector>.5 .5 .33</coeff_vector>
      </wind_obj>
      <wind_direction>${DIR}</wind_direction>
      <wind_mean_velocity>${VW}</wind_mean_velocity>
      <var_wind_gain_constants>${K}</var_wind_gain_constants>
      <var_wind_time_constants>2</var_wind_time_constants>
      <random_seed>0</random_seed>
      <update_rate>20</update_rate>
      <topic_wind_speed>/vrx/debug/wind/speed</topic_wind_speed>
      <topic_wind_direction>/vrx/debug/wind/direction</topic_wind_direction>
    </plugin>"
python3 - "$TP/TP_haeyang/haeyangnuri.sdf" "$L/60/TP_haeyang/haeyangnuri.sdf" "$PLUG" <<'EOF'
import sys
src, dst, plug = sys.argv[1:4]
s = open(src, encoding='utf-8').read()
i = s.rfind('</world>')
assert i > 0
open(dst, 'w', encoding='utf-8').write(s[:i] + plug + '\n  ' + s[i:])
EOF
echo "$L/60/TP_haeyang"
