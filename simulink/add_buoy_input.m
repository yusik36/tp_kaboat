function ss = add_buoy_input(m, pos, vrx)
%ADD_BUOY_INPUT  탐색 부표 인지 입력 부시스템 BuoyIn.  /tp/buoys (ros2/tp_search_node.py) -> Guidance
%
%   출력 (Goto 태그, 전역)
%     sb_ok    1 = 지금 k 번째 탐색 부표를 봤음 (마지막으로 받은 지 T_buoy_hold 안)
%     sb_x     그 부표 중심 NED 북 [m]  (배 위치 + 거리·방위로 바꿔 둠)
%     sb_y     그 부표 중심 NED 동 [m]
%     sb_col   본 색 1 빨강 2 초록 3 노랑 (0 = 아직 못 봄). 선회 방향은 tp_guidance 가 이 색으로 정함
%
%   고르는 법: 세 색 관측 중 알려진 k 번째 부표 좌표(G.buoy)에서 G.R_assoc 안이고 가장 가까운 것.
%     알려진 좌표는 "어느 부표를 볼지" 고르는 데만 씀 (사용자 결정 11-30: 좌표로 다가간 뒤 카메라로 잠금)
%     색은 고른 관측의 색 그대로 -> 엉뚱한 색이면 tp_guidance 가 방향을 그 색 규정대로 바꿈
%
%   GateIn 과 같은 규칙: 새 seq 만 받음, 끊기면 T_buoy_hold 뒤 sb_ok = 0 (tp_guidance 가 알려진 좌표로 내려감)
%   vrx = false (오프라인판) 이면 상수 0 -> 알려진 좌표만으로 옆걸음 선회

ss = [m '/BuoyIn'];
add_block('built-in/Subsystem', ss, 'Position', pos);
tags = {'sb_ok','sb_x','sb_y','sb_col'};

if vrx
    add_block('ros2lib/Subscribe', [ss '/BuoySub'], 'Position', [60 60 190 120]);
    set_param([ss '/BuoySub'], 'topicSource', 'Specify your own', ...
        'topic', '/tp/buoys', 'messageType', 'std_msgs/Float64MultiArray', 'sampleTime', 'Ts_ctrl');
    add_block('simulink/Signal Routing/Bus Selector', [ss '/SelBuoy'], 'Position', [280 80 330 140]);
    set_param([ss '/SelBuoy'], 'OutputSignals', 'data');
    fr = {'x_n','y_n','psi','k'};
    for i = 1:numel(fr)
        add_block('simulink/Signal Routing/From', [ss '/Fr_' fr{i}], 'GotoTag', fr{i}, ...
                  'Position', [280 160+50*i 340 180+50*i]);
    end
    add_block('simulink/User-Defined Functions/MATLAB Function', [ss '/Judge'], 'Position', [450 40 650 400]);
    rt = sfroot;
    em = rt.find('-isa', 'Stateflow.EMChart', 'Path', [ss '/Judge']);
    em.Script = judge_code();
    em.ChartUpdate = 'DISCRETE';
    em.SampleTime = 'Ts_ctrl';
    d = em.find('-isa', 'Stateflow.Data', 'Name', 'G');
    d.Scope = 'Parameter';  d.Tunable = false;
    L(ss, 'BuoySub/1', 'Judge/1');
    L(ss, 'BuoySub/2', 'SelBuoy/1');
    L(ss, 'SelBuoy/1', 'Judge/2');
    % k 는 MissionFSM 출력이라 그대로 받으면 FSM -> BuoyIn -> Guidance -> Monitor -> FSM 대수 루프 (11-30 첫 빌드)
    %   -> 한 스텝 늦춤 (W08 ModeDly, build_mission 의 KDly 와 같은 처리)
    add_block('simulink/Discrete/Unit Delay', [ss '/KDly'], 'SampleTime', 'Ts_ctrl', 'InitialCondition', '0', ...
              'Position', [370 360 400 380]);
    for i = 1:3, L(ss, ['Fr_' fr{i} '/1'], sprintf('Judge/%d', 2 + i)); end
    L(ss, 'Fr_k/1', 'KDly/1');  L(ss, 'KDly/1', 'Judge/6');
    src = @(i) sprintf('Judge/%d', i);
else
    for i = 1:numel(tags)
        add_block('simulink/Sources/Constant', [ss '/Z' num2str(i)], 'Value', '0', ...
                  'Position', [450 40+80*(i-1) 490 60+80*(i-1)]);
    end
    src = @(i) sprintf('Z%d/1', i);
end

for i = 1:numel(tags)
    y = 60 + (i-1)*80;
    add_block('simulink/Signal Routing/Goto', [ss '/Go_' tags{i}], ...
              'GotoTag', tags{i}, 'TagVisibility', 'global', 'Position', [760 y 840 y+30]);
    L(ss, src(i), ['Go_' tags{i} '/1']);
end
end

function c = judge_code()
c = strjoin({
'function [sb_ok, sb_x, sb_y, sb_col] = Judge(is_new, d, x_n, y_n, psi, k, G)'
'%#codegen'
'% d = [seq age (valid brg rng area) x 3]  색 순서 빨강 초록 노랑 (ros2/tp_search_node.py 머리말)'
'persistent seq_prev t_since bx by bc'
'if isempty(seq_prev), seq_prev = 0; t_since = 1e3; bx = 0; by = 0; bc = 0; end'
't_since = t_since + G.Ts;'
'kk = min(max(round(k), 1), 3);'
'if is_new && numel(d) >= 14 && d(1) > seq_prev'
'    seq_prev = d(1);'
'    best = G.R_assoc;  got = false;'
'    for i = 1:3'
'        j = 2 + 4*(i-1);'
'        if d(j+1) > 0.5 && d(j+3) > 0.5'
'            a = psi + d(j+2)*pi/180;'
'            px = x_n + d(j+3)*cos(a);  py = y_n + d(j+3)*sin(a);'
'            e = sqrt((px - G.buoy(kk,1))^2 + (py - G.buoy(kk,2))^2);'
'            if e < best'
'                best = e;  bx = px;  by = py;  bc = i;  got = true;'
'            end'
'        end'
'    end'
'    if got, t_since = 0; end'
'end'
'sb_ok = double(t_since <= G.T_buoy_hold);'
'sb_x = bx;  sb_y = by;  sb_col = bc;'
}, newline);
end

function L(ss, a, b)
add_line(ss, a, b, 'autorouting', 'on');
end
