function ss = add_dock_input(m, pos, vrx)
%ADD_DOCK_INPUT  도킹 표식 입력 부시스템 DockIn.  /tp/placards (ros2/tp_dock_node.py) -> MissionMonitor
%
%   출력 (Goto 태그, 전역)
%     dk_bay    지정 표식이 걸린 베이 1~3 (가장 많이 본 것). 0 = 아직 못 봄
%     dk_conf   그 베이 표의 수 (새 메시지마다 하나). Monitor 가 bay_conf 로 넘김 -> FSM 은 N_conf 이상이면 결정
%
%   고르는 법
%     1. 받은 표식 중 색·모양이 setup.m 의 지정값(G.dock_color, G.dock_shape)과 둘 다 같은 것만 (색만·모양만 보면 깨짐)
%     2. 그 방위로 배에서 쏜 광선이 판 선(북 G.plate_xn)과 만나는 동 좌표 -> 가장 가까운 베이 (G.bay_e, 2.5 m 안)
%        왼쪽부터 몇 번째인지로 고르지 않음: 가까이서는 판이 화면 밖으로 나가 차례가 밀림 (11-30 프레임 d_look_e)
%     3. HoldWP1·DockSelect(mode 2·3) 동안 표를 쌓음. WP1 에서 북향으로 서 있으면 셋이 다 보임 (d_wp1)
%        -> 대개 DockSelect 에 들어가자마자 결정되고 관측점으로 안 가도 됨
%   mode 는 FSM 출력이라 단위지연 (대수 루프 방지, BuoyIn 의 k 와 같음)
%
%   12-02 가산 F1: 태그 llm_cmd (GCS LLM 띠) 가 valid 면 그 색·모양을 지정 표식으로 씀. 바뀌면 표를 지움
%
%   vrx = false (오프라인판) 이면 상수 0 -> Monitor 가 관측점에서 G.bay_fixed 로 내려감

ss = [m '/DockIn'];
add_block('built-in/Subsystem', ss, 'Position', pos);
tags = {'dk_bay','dk_conf'};

if vrx
    add_block('ros2lib/Subscribe', [ss '/PlacSub'], 'Position', [60 60 190 120]);
    set_param([ss '/PlacSub'], 'topicSource', 'Specify your own', ...
        'topic', '/tp/placards', 'messageType', 'std_msgs/Float64MultiArray', 'sampleTime', 'Ts_ctrl');
    add_block('simulink/Signal Routing/Bus Selector', [ss '/SelPlac'], 'Position', [280 80 330 140]);
    set_param([ss '/SelPlac'], 'OutputSignals', 'data');
    fr = {'x_n','y_n','psi','mode'};
    for i = 1:numel(fr)
        add_block('simulink/Signal Routing/From', [ss '/Fr_' fr{i}], 'GotoTag', fr{i}, ...
                  'Position', [280 160+50*i 340 180+50*i]);
    end
    add_block('simulink/Discrete/Unit Delay', [ss '/ModeDly'], 'SampleTime', 'Ts_ctrl', 'InitialCondition', '0', ...
              'Position', [370 360 400 380]);
    add_block('simulink/User-Defined Functions/MATLAB Function', [ss '/Judge'], 'Position', [450 40 650 400]);
    rt = sfroot;
    em = rt.find('-isa', 'Stateflow.EMChart', 'Path', [ss '/Judge']);
    em.Script = judge_code();
    em.ChartUpdate = 'DISCRETE';
    em.SampleTime = 'Ts_ctrl';
    d = em.find('-isa', 'Stateflow.Data', 'Name', 'G');
    d.Scope = 'Parameter';  d.Tunable = false;
    L(ss, 'PlacSub/1', 'Judge/1');
    L(ss, 'PlacSub/2', 'SelPlac/1');
    L(ss, 'SelPlac/1', 'Judge/2');
    for i = 1:3, L(ss, ['Fr_' fr{i} '/1'], sprintf('Judge/%d', 2 + i)); end
    L(ss, 'Fr_mode/1', 'ModeDly/1');  L(ss, 'ModeDly/1', 'Judge/6');
    % 12-02 가산 F1: GCS LLM 띠의 지정 표식 [seq valid color shape]. GCS 입력에 dk_conf 가 있어 단위지연
    add_block('simulink/Signal Routing/From', [ss '/Fr_llm_cmd'], 'GotoTag', 'llm_cmd', 'Position', [280 420 340 440]);
    add_block('simulink/Discrete/Unit Delay', [ss '/CmdDly'], 'SampleTime', 'Ts_ctrl', 'InitialCondition', '0', ...
              'Position', [370 420 400 440]);
    L(ss, 'Fr_llm_cmd/1', 'CmdDly/1');  L(ss, 'CmdDly/1', 'Judge/7');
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
'function [dk_bay, dk_conf] = Judge(is_new, d, x_n, y_n, psi, mode, lc, G)'
'%#codegen'
'% d = [seq age n (color shape bearing score) x 3]  (ros2/tp_dock_node.py 머리말)'
'% lc = [seq valid color shape]  GCS LLM 띠 지시 (가산 F1). valid 면 setup 지정 표식 대신 씀'
'persistent seq_prev votes lc_seq'
'if isempty(seq_prev), seq_prev = 0; votes = zeros(1, 3); lc_seq = 0; end'
'm = round(mode);'
'if m <= 1, votes = zeros(1, 3); end                  % GateRun 전·중에는 쌓지 않음 (다시 시작하면 지움)'
'col = G.dock_color;  shp = G.dock_shape;'
'if lc(2) > 0.5 && lc(3) > 0.5 && lc(4) > 0.5, col = round(lc(3)); shp = round(lc(4)); end'
'if lc(1) ~= lc_seq, lc_seq = lc(1); votes = zeros(1, 3); end   % 표식이 바뀌면 표를 지우고 다시 셈'
'if is_new && numel(d) >= 15 && d(1) > seq_prev'
'    seq_prev = d(1);'
'    if (m == 2 || m == 3) && d(2) < 0.5'
'        n = min(round(d(3)), 3);'
'        for i = 1:n'
'            j = 3 + 4*(i-1);'
'            if round(d(j+1)) == col && round(d(j+2)) == shp'
'                a = psi + d(j+3)*pi/180;'
'                if cos(a) > 0.2'
'                    t = (G.plate_xn - x_n)/cos(a);'
'                    e = y_n + t*sin(a);'
'                    [ed, b] = min(abs(G.bay_e - e));'
'                    if ed < 2.5, votes(b) = votes(b) + 1; end'
'                end'
'            end'
'        end'
'    end'
'end'
'[vm, vb] = max(votes);'
'if vm > 0, dk_bay = vb; else, dk_bay = 0; end'
'dk_conf = vm;'
}, newline);
end

function L(ss, a, b)
add_line(ss, a, b, 'autorouting', 'on');
end
