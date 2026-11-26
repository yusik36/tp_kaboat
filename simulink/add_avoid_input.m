function ss = add_avoid_input(m, pos, vrx)
%ADD_AVOID_INPUT  W09 회피기 이음새 AvoidIn.  /vfh/command·/vfh/oa_flag -> Guidance,  Guidance 목표점 -> /usv/state/goal_enu
%
%   가져온 것: 강의 W09_simulink/build_w09_models.m 의 AvoidSeam(스위치 + 명령 나이)과 GoalPublisher
%     - Take = oa_flag AND (마지막 /vfh/command 뒤 T_oa 초 안). 노드가 죽으면 마지막 oa_flag=true 가
%       남아 있을 수 있으므로 명령 나이를 같이 봄
%     - /vfh/command : geometry_msgs/Twist  linear.x = 안전 속력 [m/s], angular.z = 절대 침로 (ENU, rad)
%     - /usv/state/goal_enu : geometry_msgs/Point  x = 동, y = 북
%   바꾼 것: 스위치를 블록 대신 MATLAB Function 하나로 (GateIn 과 같은 꼴). ENU -> NED 변환을 여기서 함
%
%   출력 (Goto 태그, 전역)
%     oa_ok     1 = oa_chi·oa_u 를 써도 됨
%     oa_chi    회피 침로 [rad] NED
%     oa_u      회피 속력 [m/s]
%     vfh_seen  회피기 명령을 한 번이라도 받았음 (Guidance 가 굵은 경유점을 쓸지 고름)
%   입력 (From 태그): goal_x goal_y (Guidance 가 지금 쫓는 경유점, NED)
%
%   vrx = false (오프라인판) 이면 상수 0 -> 지금까지의 지그재그 LOS 그대로

ss = [m '/AvoidIn'];
add_block('built-in/Subsystem', ss, 'Position', pos);
tags = {'oa_ok','oa_chi','oa_u','vfh_seen'};

if vrx
    add_block('ros2lib/Subscribe', [ss '/CmdSub'], 'Position', [60 60 190 120]);
    set_param([ss '/CmdSub'], 'topicSource', 'Specify your own', ...
        'topic', '/vfh/command', 'messageType', 'geometry_msgs/Twist', 'sampleTime', 'Ts_ctrl');
    add_block('simulink/Signal Routing/Bus Selector', [ss '/SelCmd'], 'Position', [280 70 330 130]);
    set_param([ss '/SelCmd'], 'OutputSignals', 'linear.x,angular.z');
    add_block('ros2lib/Subscribe', [ss '/FlagSub'], 'Position', [60 200 190 260]);
    set_param([ss '/FlagSub'], 'topicSource', 'Specify your own', ...
        'topic', '/vfh/oa_flag', 'messageType', 'std_msgs/Bool', 'sampleTime', 'Ts_ctrl');
    add_block('simulink/Signal Routing/Bus Selector', [ss '/SelFlag'], 'Position', [280 210 330 250]);
    set_param([ss '/SelFlag'], 'OutputSignals', 'data');
    add_block('simulink/Sources/Constant', [ss '/Toa'], 'Value', 'G.T_oa', 'Position', [280 300 340 320]);
    add_block('simulink/User-Defined Functions/MATLAB Function', [ss '/Seam'], 'Position', [450 40 650 360]);
    rt = sfroot;
    em = rt.find('-isa', 'Stateflow.EMChart', 'Path', [ss '/Seam']);
    em.Script = seam_code();
    em.ChartUpdate = 'DISCRETE';
    em.SampleTime = 'Ts_ctrl';
    L(ss, 'CmdSub/2', 'SelCmd/1');
    L(ss, 'FlagSub/2', 'SelFlag/1');
    L(ss, 'CmdSub/1', 'Seam/1');
    L(ss, 'SelCmd/1', 'Seam/2');
    L(ss, 'SelCmd/2', 'Seam/3');
    L(ss, 'SelFlag/1', 'Seam/4');
    L(ss, 'Toa/1', 'Seam/5');
    src = @(i) sprintf('Seam/%d', i);

    % --- 목표점 내보내기 (W09 GoalPublisher): NED goal_x(북) goal_y(동) -> ENU Point(x 동, y 북)
    add_block('simulink/Signal Routing/From', [ss '/Fr_gx'], 'GotoTag', 'goal_x', 'Position', [60 460 120 480]);
    add_block('simulink/Signal Routing/From', [ss '/Fr_gy'], 'GotoTag', 'goal_y', 'Position', [60 520 120 540]);
    add_block('ros2lib/Blank Message', [ss '/BlankGoal'], 'Position', [200 400 300 440]);
    set_param([ss '/BlankGoal'], 'messageType', 'geometry_msgs/Point', 'SampleTime', 'Ts_ctrl');
    add_block('simulink/Signal Routing/Bus Assignment', [ss '/SetGoal'], 'Position', [380 400 430 560]);
    set_param([ss '/SetGoal'], 'AssignedSignals', 'x,y');
    add_block('ros2lib/Publish', [ss '/PubGoal'], 'Position', [520 450 640 510]);
    set_param([ss '/PubGoal'], 'topicSource', 'Specify your own', ...
        'topic', '/usv/state/goal_enu', 'messageType', 'geometry_msgs/Point');
    L(ss, 'BlankGoal/1', 'SetGoal/1');
    L(ss, 'Fr_gy/1', 'SetGoal/2');      % ENU x = 동 = NED y
    L(ss, 'Fr_gx/1', 'SetGoal/3');      % ENU y = 북 = NED x
    L(ss, 'SetGoal/1', 'PubGoal/1');
else
    for i = 1:numel(tags)
        add_block('simulink/Sources/Constant', [ss '/Z' num2str(i)], 'Value', '0', ...
                  'Position', [450 40+80*(i-1) 490 60+80*(i-1)]);
    end
    src = @(i) sprintf('Z%d/1', i);
    % 오프라인판에서도 goal_x·goal_y Goto 가 받는 쪽이 있어야 함 -> Terminator 로 받음
    add_block('simulink/Signal Routing/From', [ss '/Fr_gx'], 'GotoTag', 'goal_x', 'Position', [60 460 120 480]);
    add_block('simulink/Signal Routing/From', [ss '/Fr_gy'], 'GotoTag', 'goal_y', 'Position', [60 520 120 540]);
    add_block('simulink/Sinks/Terminator', [ss '/Tgx'], 'Position', [200 460 220 480]);
    add_block('simulink/Sinks/Terminator', [ss '/Tgy'], 'Position', [200 520 220 540]);
    L(ss, 'Fr_gx/1', 'Tgx/1');
    L(ss, 'Fr_gy/1', 'Tgy/1');
end

for i = 1:numel(tags)
    y = 60 + (i-1)*80;
    add_block('simulink/Signal Routing/Goto', [ss '/Go_' tags{i}], ...
              'GotoTag', tags{i}, 'TagVisibility', 'global', 'Position', [760 y 840 y+30]);
    L(ss, src(i), ['Go_' tags{i} '/1']);
end
end

function c = seam_code()
c = strjoin({
'function [oa_ok, oa_chi, oa_u, vfh_seen] = Seam(is_new, u_cmd, yaw_enu, flag, T_oa)'
'%#codegen'
'persistent age seen chi_last u_last'
'if isempty(age), age = 1e3; seen = 0; chi_last = 0; u_last = 0; end'
'Ts = 0.05;'
'age = age + Ts;'
'% 속력 0 명령은 회피기의 "Sensor input stale — Stopping" 순간 (약 33 s 마다 0.1~0.15 s, 11-26 실측).'
'% 그때 angular.z 도 믿을 수 없으므로 새 명령으로 치지 않음 -> 마지막 정상 침로를 T_oa 동안 유지'
'if is_new && u_cmd > 1e-3'
'    age = 0;  seen = 1;'
'    c = pi/2 - yaw_enu;                 % ENU 침로 -> NED 침로'
'    chi_last = atan2(sin(c), cos(c));'
'    u_last = u_cmd;'
'end'
'oa_ok = double(flag && age <= T_oa);'
'oa_chi = chi_last;  oa_u = u_last;  vfh_seen = seen;'
}, newline);
end

function L(ss, a, b)
add_line(ss, a, b, 'autorouting', 'on');
end
