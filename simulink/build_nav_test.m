function build_nav_test()
%BUILD_NAV_TEST  Navigation 검증용 모델 tp_nav_test.slx 를 만든다
%
%   정해진 추력 패턴으로 배를 움직이고 Nav 출력과 참값을 기록함
%     0~5 s    정지
%     5~20 s   직진      FL = FR = 150 N
%     20~35 s  선회      FL = 200 N, FR = 0
%     35~50 s  선수추진기만 FB = 150 N (옆으로 밀림 + 선회)
%     50~60 s  정지
%   분석은 scripts/check_nav.m

mdl = 'tp_nav_test';
here = fileparts(mfilename('fullpath'));
if bdIsLoaded(mdl), close_system(mdl, 0); end
f = fullfile(here, [mdl '.slx']);
if exist(f, 'file'), delete(f); end
load_system('ros2lib');

new_system(mdl);
set_param(mdl, 'SolverType', 'Fixed-step', 'SolverName', 'FixedStepDiscrete', ...
          'FixedStep', 'Ts_ctrl', 'StopTime', '60', ...
          'EnablePacing', 'on', 'PacingRate', '1', ...
          'InitFcn', sprintf('tp_init(''%s'');', mdl), ...
          'StopFcn', sprintf('tp_stop(''%s'');', mdl));

add_navigation(mdl, [420 300 560 420]);
add_thrusters(mdl, [420 60 560 220]);

add_block('simulink/Sources/Digital Clock', [mdl '/Clock'], 'SampleTime', 'Ts_ctrl', ...
          'Position', [40 120 80 150]);
add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/Pattern'], 'Position', [160 80 300 200]);
rt = sfroot;
em = rt.find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/Pattern']);
em.Script = strjoin({
'function [FL, FR, FB] = Pattern(t)'
'FL = 0; FR = 0; FB = 0;'
'if t >= 5 && t < 20'
'    FL = 150; FR = 150;'
'elseif t >= 20 && t < 35'
'    FL = 200; FR = 0;'
'elseif t >= 35 && t < 50'
'    FB = 150;'
'end'
}, newline);
add_line(mdl, 'Clock/1', 'Pattern/1', 'autorouting', 'on');
for k = 1:3
    add_line(mdl, sprintf('Pattern/%d', k), sprintf('Thrusters/%d', k), 'autorouting', 'on');
end

% 기록: Nav 출력 9 개 + 추력 3 개
tags = {'x_n','y_n','psi','u','v','r','x_true','y_true','nav_ok'};
add_block('simulink/Signal Routing/Mux', [mdl '/Mux'], 'Inputs', '12', 'Position', [760 60 770 560]);
for i = 1:numel(tags)
    y = 40 + (i-1)*45;
    add_block('simulink/Signal Routing/From', [mdl '/Fr_' tags{i}], 'GotoTag', tags{i}, ...
              'Position', [640 y 700 y+20]);
    add_line(mdl, ['Fr_' tags{i} '/1'], sprintf('Mux/%d', i), 'autorouting', 'on');
end
for k = 1:3
    add_line(mdl, sprintf('Pattern/%d', k), sprintf('Mux/%d', 9 + k), 'autorouting', 'on');
end
add_block('simulink/Sinks/To Workspace', [mdl '/log_nav'], 'VariableName', 'log_nav', ...
          'SaveFormat', 'Timeseries', 'SampleTime', 'Ts_ctrl', 'Position', [840 290 920 320]);
add_line(mdl, 'Mux/1', 'log_nav/1', 'autorouting', 'on');

save_system(mdl, f);
fprintf('만듦: %s\n', f);
end
