function ss = add_gate_input(m, pos, vrx)
%ADD_GATE_INPUT  게이트 인지 입력 부시스템 GateIn.  /tp/gate (ros2/tp_gate_node.py) -> Guidance
%
%   출력 (Goto 태그, 전역)
%     gate_ok     1 = gate_chi 를 써도 됨
%     gate_chi    목표점 방향 [rad] NED 침로. 받은 순간의 psi 에 상대방위를 더해 절대값으로 바꿔 둠
%                 (유지하는 동안 배가 돌아도 같은 방향을 가리키게)
%     gate_rng    목표점 거리 [m]
%     gate_npass  인지로 센 통과 게이트 수 (기록·비교용. GateRun 종료는 아직 Monitor 의 게이트선 수)
%     gate_state  0 LOST 1 OK 2 ONE_SIDE 3 BLOCKED
%
%   판단 규칙은 피지카 judgment_node 에서 가져옴 (AMET 2026, 본인 작업)
%     - 새 메시지(seq 증가)이고 valid 일 때만 받아들임. 낡은 값으로 몰지 않음
%     - 순간 끊기면 마지막 좋은 침로를 T_hold(0.5 s) 동안 유지한 뒤 gate_ok = 0
%       -> Guidance 가 알려진 좌표 LOS 로 내려감 (평균 내서 뭉개지 않음)
%     - 파이썬 노드는 C2 때문에 방위·거리만 냄. 침로 지령은 여기와 tp_guidance 가 만듦
%
%   vrx = false (오프라인판) 이면 상수 0 만 냄 -> 지금까지의 LOS 동작 그대로

ss = [m '/GateIn'];
add_block('built-in/Subsystem', ss, 'Position', pos);
tags = {'gate_ok','gate_chi','gate_rng','gate_npass','gate_state'};

if vrx
    add_block('ros2lib/Subscribe', [ss '/GateSub'], 'Position', [60 60 190 120]);
    set_param([ss '/GateSub'], 'topicSource', 'Specify your own', ...
        'topic', '/tp/gate', 'messageType', 'std_msgs/Float64MultiArray', 'sampleTime', 'Ts_ctrl');
    add_block('simulink/Signal Routing/Bus Selector', [ss '/SelGate'], 'Position', [280 80 330 140]);
    set_param([ss '/SelGate'], 'OutputSignals', 'data');
    add_block('simulink/Signal Routing/From', [ss '/Fr_psi'], 'GotoTag', 'psi', 'Position', [280 200 340 220]);
    add_block('simulink/Sources/Constant', [ss '/Thold'], 'Value', 'G.T_gate_hold', 'Position', [280 260 340 280]);
    add_block('simulink/User-Defined Functions/MATLAB Function', [ss '/Judge'], 'Position', [450 40 650 400]);
    rt = sfroot;
    em = rt.find('-isa', 'Stateflow.EMChart', 'Path', [ss '/Judge']);
    em.Script = judge_code();
    em.ChartUpdate = 'DISCRETE';
    em.SampleTime = 'Ts_ctrl';
    L(ss, 'GateSub/2', 'SelGate/1');
    L(ss, 'GateSub/1', 'Judge/1');
    L(ss, 'SelGate/1', 'Judge/2');
    L(ss, 'Fr_psi/1', 'Judge/3');
    L(ss, 'Thold/1', 'Judge/4');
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
'function [gate_ok, gate_chi, gate_rng, gate_npass, gate_state] = Judge(is_new, d, psi, T_hold)'
'%#codegen'
'% d = [seq valid state bearing_deg range n_passed n_ahead age]  (ros2/tp_gate_node.py 머리말)'
'persistent seq_prev chi_last rng_last t_since npass state'
'if isempty(seq_prev), seq_prev = 0; chi_last = 0; rng_last = 0; t_since = 1e3; npass = 0; state = 0; end'
'Ts = 0.05;'
't_since = t_since + Ts;'
'if is_new && numel(d) >= 8 && d(1) > seq_prev'
'    seq_prev = d(1);'
'    npass = d(6);  state = d(3);'
'    if d(2) > 0.5'
'        c = psi + d(4)*pi/180;'
'        chi_last = atan2(sin(c), cos(c));'
'        rng_last = d(5);'
'        t_since = 0;'
'    end'
'end'
'gate_ok = double(t_since <= T_hold);'
'gate_chi = chi_last;  gate_rng = rng_last;  gate_npass = npass;  gate_state = state;'
}, newline);
end

function L(ss, a, b)
add_line(ss, a, b, 'autorouting', 'on');
end
