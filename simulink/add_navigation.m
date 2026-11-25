function ss = add_navigation(m, pos)
%ADD_NAVIGATION  Navigation 부시스템: GPS → 위치, 오도메트리 → 선수각·속도
%
%   출력은 포트가 아니라 Goto 태그 (다른 블록이 From 으로 받음)
%     x_n y_n psi u v r nav_ok x_true y_true
%   출처: 강의 저장소 TP_manual/build_tp_manual.m 의 addNavigation 을 이 저장소 규칙
%         (Ts_ctrl, setup.m 의 lat0·lon0·d_gps)에 맞춰 옮김
%
%   좌표
%     위치 x_n(북) y_n(동): GPS 위도·경도를 원점 기준으로 평면 근사, 안테나 → 선체 중심 보정
%     선수각 psi: 오도메트리 쿼터니언 yaw_ENU → psi_NED = pi/2 - yaw_ENU
%     속도 u v r: 오도메트리 twist 를 선체 FLU 로 보고 FRD 로 (u = bx, v = -by, r = -wz)
%                 이 가정은 scripts/check_nav.m 으로 검증함
%     x_true y_true: 오도메트리 위치(가제보 참값). 비교용으로만 씀

ss = [m '/Navigation'];
add_block('built-in/Subsystem', ss, 'Position', pos);

add_block('ros2lib/Subscribe', [ss '/GpsSub'], 'Position', [60 60 190 120]);
set_param([ss '/GpsSub'], 'topicSource', 'Specify your own', ...
    'topic', '/wamv/sensors/gps/gps/fix', 'messageType', 'sensor_msgs/NavSatFix', 'sampleTime', 'Ts_ctrl');
add_block('simulink/Signal Routing/Bus Selector', [ss '/SelGps'], 'Position', [280 150 330 250]);
set_param([ss '/SelGps'], 'OutputSignals', 'latitude,longitude');

add_block('ros2lib/Subscribe', [ss '/OdomSub'], 'Position', [60 330 190 390]);
set_param([ss '/OdomSub'], 'topicSource', 'Specify your own', ...
    'topic', '/wamv/sensors/position/ground_truth_odometry', 'messageType', 'nav_msgs/Odometry', ...
    'sampleTime', 'Ts_ctrl');
add_block('simulink/Signal Routing/Bus Selector', [ss '/SelOdom'], 'Position', [280 290 330 760]);
set_param([ss '/SelOdom'], 'OutputSignals', ...
    ['pose.pose.position.x,pose.pose.position.y,' ...
     'pose.pose.orientation.x,pose.pose.orientation.y,' ...
     'pose.pose.orientation.z,pose.pose.orientation.w,' ...
     'twist.twist.linear.x,twist.twist.linear.y,twist.twist.angular.z']);

cst(ss, 'lat0', 'lat0',  [280 800 330 830]);
cst(ss, 'lon0', 'lon0',  [280 860 330 890]);
cst(ss, 'dgps', 'd_gps', [280 920 330 950]);

add_block('simulink/User-Defined Functions/MATLAB Function', [ss '/Nav'], 'Position', [520 40 720 980]);
rt = sfroot;
em = rt.find('-isa', 'Stateflow.EMChart', 'Path', [ss '/Nav']);
em.Script = nav_code();

L(ss, 'GpsSub/2', 'SelGps/1');
L(ss, 'OdomSub/2', 'SelOdom/1');
L(ss, 'GpsSub/1', 'Nav/1');
L(ss, 'OdomSub/1', 'Nav/2');
L(ss, 'SelGps/1', 'Nav/3');
L(ss, 'SelGps/2', 'Nav/4');
for i = 1:9
    L(ss, sprintf('SelOdom/%d', i), sprintf('Nav/%d', 4 + i));
end
L(ss, 'lat0/1', 'Nav/14');
L(ss, 'lon0/1', 'Nav/15');
L(ss, 'dgps/1', 'Nav/16');

tags = {'x_n','y_n','psi','u','v','r','x_true','y_true','nav_ok'};
for i = 1:numel(tags)
    y = 60 + (i-1)*100;
    add_block('simulink/Signal Routing/Goto', [ss '/Go_' tags{i}], ...
              'GotoTag', tags{i}, 'TagVisibility', 'global', 'Position', [820 y 900 y+30]);
    L(ss, sprintf('Nav/%d', i), ['Go_' tags{i} '/1']);
end
end

function cst(ss, name, val, p)
add_block('simulink/Sources/Constant', [ss '/' name], 'Value', val, 'Position', p);
end

function L(ss, a, b)
add_line(ss, a, b, 'autorouting', 'on');
end

function c = nav_code()
c = strjoin({
'function [x_n, y_n, psi, u, v, r, x_true, y_true, nav_ok] = Nav(gps_new, odo_new, lat, lon, ex, ey, qx, qy, qz, qw, bx, by, wz, lat0, lon0, d_gps)'
'%#codegen'
'% 가드: Subscribe 는 첫 메시지 전에 0 으로 채운 버스를 냄. IsNew 깃발을 붙잡아 둠'
'persistent seen_gps seen_odo'
'if isempty(seen_gps), seen_gps = false; seen_odo = false; end'
'if gps_new, seen_gps = true; end'
'if odo_new, seen_odo = true; end'
'nav_ok = double(seen_gps && seen_odo);'
''
'% 선수각: 쿼터니언 -> yaw_ENU -> psi_NED = pi/2 - yaw_ENU'
'yaw = atan2(2*(qw*qz + qx*qy), 1 - 2*(qy*qy + qz*qz));'
'p   = pi/2 - yaw;'
'psi = atan2(sin(p), cos(p));'
''
'% 속도: twist 를 선체 FLU 로 보고 FRD 로 (y, z 축 부호 반전)'
'u =  bx;   v = -by;   r = -wz;'
''
'% 참값 위치: ENU 의 y 가 북, x 가 동'
'x_true = ey;   y_true = ex;'
''
'% GPS 위치: 평면 근사 (WGS84)'
'a  = 6378137.0;'
'e2 = 6.69437999014e-3;'
's2 = sind(lat0)^2;'
'Rm = a*(1 - e2)/(1 - e2*s2)^1.5;'
'Rn = a/sqrt(1 - e2*s2);'
'xa = (lat - lat0)*pi/180*Rm;'
'ya = (lon - lon0)*pi/180*Rn*cosd(lat0);'
''
'% 안테나 -> 선체 중심 (안테나가 중심 뒤 d_gps)'
'x_n = xa + d_gps*cos(psi);'
'y_n = ya + d_gps*sin(psi);'
''
'if nav_ok < 0.5'
'    x_n = 0; y_n = 0; psi = 0; u = 0; v = 0; r = 0; x_true = 0; y_true = 0;'
'end'
}, newline);
end
