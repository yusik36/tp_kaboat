function build_fsm_test()
%BUILD_FSM_TEST  MissionFSM 만 떼어 시험하는 모델 tp_fsm_test.slx 를 만든다
%
%   가제보 없이 전이 순서만 본다. 가짜 입력 블록(Stub)이 지금 mode 에 들어온 지
%   몇 초가 지났는지를 보고 조건 플래그를 세운다.
%     - stall_mode 와 같은 mode 에서는 아무 플래그도 세우지 않음 → 타임아웃 경로 시험
%   실행은 scripts/test_fsm.m

mdl = 'tp_fsm_test';
here = fileparts(mfilename('fullpath'));
if bdIsLoaded(mdl), close_system(mdl, 0); end
f = fullfile(here, [mdl '.slx']);
if exist(f, 'file'), delete(f); end

new_system(mdl);
set_param(mdl, 'Solver', 'FixedStepDiscrete', 'FixedStep', 'Ts_ctrl', ...
          'StopTime', '120', 'SaveOutput', 'on', 'ReturnWorkspaceOutputs', 'on');

% 차트
add_mission_fsm([mdl '/MissionFSM'], [420 60 600 400]);

% 시간
add_block('simulink/Sources/Digital Clock', [mdl '/Clock'], ...
          'SampleTime', 'Ts_ctrl', 'Position', [30 60 70 90]);
add_block('simulink/Sources/Constant', [mdl '/Stall'], ...
          'Value', 'stall_mode', 'Position', [30 130 70 160]);

% mode, k 를 한 스텝 늦춰 되먹임 (대수 루프 끊기)
add_block('simulink/Discrete/Unit Delay', [mdl '/ModeDly'], ...
          'SampleTime', 'Ts_ctrl', 'InitialCondition', '0', 'Position', [660 330 700 360]);
add_block('simulink/Discrete/Unit Delay', [mdl '/KDly'], ...
          'SampleTime', 'Ts_ctrl', 'InitialCondition', '0', 'Position', [660 390 700 420]);

% 가짜 입력
add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/Stub'], ...
          'Position', [170 60 330 400]);
rt = sfroot;
em = rt.find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/Stub']);
em.Script = stub_code();

% 로깅
outs = {'seg','mode','k','bay','fail'};
for i = 1:5
    add_block('simulink/Sinks/Out1', [mdl '/' outs{i}], ...
              'Position', [780 60+(i-1)*60 810 80+(i-1)*60], 'Port', num2str(i));
    add_line(mdl, sprintf('MissionFSM/%d', i), sprintf('%s/1', outs{i}), 'autorouting', 'on');
end

% 배선
add_line(mdl, 'Clock/1', 'Stub/3', 'autorouting', 'on');
add_line(mdl, 'Stall/1', 'Stub/4', 'autorouting', 'on');
add_line(mdl, 'MissionFSM/2', 'ModeDly/1', 'autorouting', 'on');
add_line(mdl, 'MissionFSM/3', 'KDly/1', 'autorouting', 'on');
add_line(mdl, 'ModeDly/1', 'Stub/1', 'autorouting', 'on');
add_line(mdl, 'KDly/1', 'Stub/2', 'autorouting', 'on');
for i = 1:9
    add_line(mdl, sprintf('Stub/%d', i), sprintf('MissionFSM/%d', i), 'autorouting', 'on');
end

save_system(mdl, f);
fprintf('만듦: %s\n', f);
end

function c = stub_code()
c = strjoin({
'function [nav_ok, gate_cnt, at_pt, hold_ok, align_ok, bay_id, bay_conf, orbit_deg, fin_cross] = Stub(mode, k, t, stall_mode)'
'% 가짜 입력: 지금 mode 에 들어온 지 tau 초가 지나면 그 mode 의 조건을 세움'
'persistent last_mode last_k t0'
'if isempty(last_mode), last_mode = -1; last_k = -1; t0 = 0; end'
'if mode ~= last_mode || k ~= last_k'
'    last_mode = mode; last_k = k; t0 = t;'
'end'
'tau = t - t0;'
'nav_ok = double(t > 1.0);'
'gate_cnt = 0; at_pt = 0; hold_ok = 0; align_ok = 0;'
'bay_id = 0; bay_conf = 0; orbit_deg = 0; fin_cross = 0;'
'if mode == stall_mode'
'    return;   % 이 mode 에서는 아무 조건도 안 세움 → 타임아웃 시험'
'end'
'switch mode'
'    case 1'
'        gate_cnt = min(6, floor(tau / 1.0));     % 1 초마다 게이트 하나'
'    case {2, 7, 11}'
'        hold_ok = double(tau > 2.0);'
'    case 3'
'        bay_id = 2; bay_conf = floor(tau / 0.05); % 가운데 베이를 계속 봄'
'    case {4, 6, 8, 9}'
'        at_pt = double(tau > 2.0);'
'    case 5'
'        align_ok = double(tau > 2.0);'
'    case 10'
'        orbit_deg = 90 * tau;                     % 4 초에 한 바퀴'
'    case 12'
'        fin_cross = double(tau > 3.0);'
'end'
}, newline);
end
