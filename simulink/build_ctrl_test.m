function build_ctrl_test()
%BUILD_CTRL_TEST  Control 검증용 모델 tp_ctrl_test 를 만든다 (가제보에 붙음)
%
%   출발선 남쪽 빈 물에서 지령을 단계로 바꿔 가며 반응을 봄 (좌표는 ENU 로 적음)
%     P1   0~30 s  위치 유지 (0, -32), 북향       출발 표류를 되돌리는가
%     P2  30~60 s  (0, -37) 로 5 m 후진, 북향      선수각을 지킨 채 뒤로
%     P3  60~90 s  (-4, -37) 로 4 m 옆걸음, 북향    선수추진기 횡이동 (D6 미리보기)
%     P4  90~120 s 제자리에서 동향으로 90 도 회전
%     P5 120~140 s 속도 추종 mode: 남쪽 0.8 m/s     LOS 계열 mode 의 길 (D5 미리보기)
%     P6 140~170 s 위치 유지 (-4, -50), 남향
%   분석은 scripts/check_ctrl.m

mdl = 'tp_ctrl_test';
here = fileparts(mfilename('fullpath'));
if bdIsLoaded(mdl), close_system(mdl, 0); end
load_system('ros2lib');
new_system(mdl);
set_param(mdl, 'SolverType', 'Fixed-step', 'SolverName', 'FixedStepDiscrete', ...
          'FixedStep', 'Ts_ctrl', 'StopTime', '170', ...
          'EnablePacing', 'on', 'PacingRate', '1', ...
          'InitFcn', sprintf('tp_init(''%s'');', mdl), ...
          'StopFcn', sprintf('tp_stop(''%s'');', mdl));

add_navigation(mdl, [40 500 180 620]);
add_control(mdl, [420 60 560 300]);
add_thrusters(mdl, [700 60 840 220]);

add_block('simulink/Sources/Digital Clock', [mdl '/Clock'], 'SampleTime', 'Ts_ctrl', 'Position', [40 150 80 180]);
add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/Pattern'], 'Position', [160 60 320 300]);
rt = sfroot;
em = rt.find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/Pattern']);
em.Script = strjoin({
'function [x_ref, y_ref, xd_ff, yd_ff, psi_ref, pos_mode, phase] = Pattern(t)'
'% 지령 패턴. 위치는 ENU 로 적고 NED 로 내보냄: x_n = 북 = y_e, y_n = 동 = x_e'
'e = 0; n = -32; psi_ref = 0; pos_mode = 1; xd_ff = 0; yd_ff = 0; phase = 1;'
'if t >= 30,  e = 0;  n = -37; phase = 2; end'
'if t >= 60,  e = -4; n = -37; phase = 3; end'
'if t >= 90,  psi_ref = pi/2; phase = 4; end'
'if t >= 120, pos_mode = 0; xd_ff = -0.8; yd_ff = 0; psi_ref = pi; phase = 5; end'
'if t >= 140, pos_mode = 1; e = -4; n = -50; psi_ref = pi; phase = 6; end'
'x_ref = n;  y_ref = e;'
}, newline);
add_line(mdl, 'Clock/1', 'Pattern/1', 'autorouting', 'on');
for k = 1:6
    add_line(mdl, sprintf('Pattern/%d', k), sprintf('Control/%d', k), 'autorouting', 'on');
end
for k = 1:3
    add_line(mdl, sprintf('Control/%d', k), sprintf('Thrusters/%d', k), 'autorouting', 'on');
end

% 기록 (열 순서는 check_ctrl.m 과 같음)
%  1 phase 2 x_n 3 y_n 4 psi 5 u 6 v 7 r 8 x_ref 9 y_ref 10 psi_ref 11 u_cmd 12 v_cmd
%  13 FL 14 FR 15 FB 16 pos_mode 17 nav_ok
tags = {'x_n','y_n','psi','u','v','r'};
add_block('simulink/Signal Routing/Mux', [mdl '/Mux'], 'Inputs', '17', 'Position', [1000 60 1010 700]);
add_line(mdl, 'Pattern/7', 'Mux/1', 'autorouting', 'on');
for i = 1:6
    fr(mdl, tags{i}, [880 330+(i-1)*35], 1 + i);
end
add_line(mdl, 'Pattern/1', 'Mux/8', 'autorouting', 'on');
add_line(mdl, 'Pattern/2', 'Mux/9', 'autorouting', 'on');
add_line(mdl, 'Pattern/5', 'Mux/10', 'autorouting', 'on');
fr(mdl, 'u_cmd', [880 560], 11);
fr(mdl, 'v_cmd', [880 595], 12);
for k = 1:3
    add_line(mdl, sprintf('Control/%d', k), sprintf('Mux/%d', 12 + k), 'autorouting', 'on');
end
add_line(mdl, 'Pattern/6', 'Mux/16', 'autorouting', 'on');
fr(mdl, 'nav_ok', [880 630], 17);
add_block('simulink/Sinks/To Workspace', [mdl '/log_ctrl'], 'VariableName', 'log_ctrl', ...
          'SaveFormat', 'Timeseries', 'SampleTime', 'Ts_ctrl', 'Position', [1080 370 1160 400]);
add_line(mdl, 'Mux/1', 'log_ctrl/1', 'autorouting', 'on');

f = fullfile(here, [mdl '.slx']);
try
    save_system(mdl, f);
    fprintf('만듦: %s\n', f);
catch e
    fprintf('메모리에만 만듦 (저장 실패: %s)\n', e.message);
end
end

function fr(mdl, tag, xy, port)
add_block('simulink/Signal Routing/From', [mdl '/Fr_' tag], 'GotoTag', tag, ...
          'Position', [xy(1) xy(2) xy(1)+60 xy(2)+20]);
add_line(mdl, ['Fr_' tag '/1'], sprintf('Mux/%d', port), 'autorouting', 'on');
end
