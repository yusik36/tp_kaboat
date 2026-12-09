function R = run_hold_test(use_rl, T, tag)
%RUN_HOLD_TEST  가산 F4 비교 실험: 가제보에서 HoldWP1 위치유지만 T 초 동안 돌림 (PID 단독 vs PID + residual)
%   use_rl : 0 = PID 단독, 1 = PID + residual RL
%   T      : 시뮬레이션 시간 [s] (기본 120). 앞 20 s 는 자리잡기로 보고 RMS 에서 뺌
%   tag    : 로그 이름에 붙일 말 (예 'wind12')
%   준비: 외란 월드면 TP_WIND="12 4 240" bash run_all.sh, 기본 월드면 bash run_all.sh 로 띄운 뒤
%         MATLAB:  setup; R = run_hold_test(1, 120, 'wind12');
%   배를 WP1 유지점(동 -3, 북 10, 북향)으로 순간이동 (채점 주행이 아님). 유지 판정·시간 제한을 늘려
%   HoldWP1 에 계속 머물게 함. 끝나면 setup 값으로 되돌림. 결과는 logs/f4_hold_<tag>_<pid|rl>_<시각>.mat
if nargin < 1, use_rl = 1; end
if nargin < 2, T = 120; end
if nargin < 3, tag = 'test'; end
mdl = 'tp_mission_vrx';
G = evalin('base', 'G');  G0 = G;  To0 = evalin('base', 'To_Hold');
G.use_rl = use_rl;  G.T_hold = 1e4;
assignin('base', 'G', G);  assignin('base', 'To_Hold', 1e4);  assignin('base', 'Start_seg', 2);
c = onCleanup(@() restore(G0, To0));

% 순간이동은 StartFcn (컴파일·tp_init 이 끝나고 주행 직전) 에서 함. 미리 옮기면 준비하는 20~30 s 동안
% 바람에 10 m 넘게 떠밀림 (12-09 외란 월드). 옮기기 전에 추진기 명령을 0 으로 (앞 시행의 마지막 추력이 남음)
if ~bdIsLoaded(mdl), load_system(mdl); end
st0 = get_param(mdl, 'StopTime');  sf0 = get_param(mdl, 'StartFcn');
set_param(mdl, 'StopTime', num2str(T), 'StartFcn', 'run_hold_test_teleport');
c2 = onCleanup(@() set_param(mdl, 'StopTime', st0, 'StartFcn', sf0));
name = {'PID 단독', 'PID + residual RL'};
fprintf('\n=== F4 위치유지 시험 (%s, %s, %g s) ===\n', tag, name{use_rl + 1}, T);
out = sim(mdl);
D = squeeze(out.log_tp.Data);  t = out.log_tp.Time;
if size(D, 1) ~= numel(t), D = D.'; end
R = hold_metrics(t, D, 20);
R.use_rl = use_rl;  R.tag = tag;  R.T = T;
fprintf('  위치 RMS %.3f m (참값 %.3f), 최대 %.3f m, 선수 RMS %.2f°, 추력 평균 %.0f N, 개입 %.0f %%, 보정력 평균 %.0f N\n', ...
        R.rms, R.rms_true, R.emax, R.psi_rms, R.Fmean, 100*R.act, R.res_mean);
f = fullfile(fileparts(mfilename('fullpath')), '..', 'logs', ...
             sprintf('f4_hold_%s_%s_%s.mat', tag, ternary(use_rl, 'rl', 'pid'), datestr(now, 'mmdd_HHMM')));
log_tp = out.log_tp;  save(f, 'log_tp', 'R');
fprintf('  기록: %s\n', f);
end

function R = hold_metrics(t, D, t0)
q = t >= t0 & D(:, 2) == 2;                     % HoldWP1 (mode 2) 에서 자리잡은 뒤
e  = hypot(D(q, 12) - D(q, 6), D(q, 13) - D(q, 7));          % 지령 - 항법 위치
et = hypot(D(q, 12) - D(q, 28), D(q, 13) - D(q, 29));        % 지령 - 참값 위치
ep = angle(exp(1j*(D(q, 14) - D(q, 8))))*180/pi;
R.rms = sqrt(mean(e.^2));  R.rms_true = sqrt(mean(et.^2));  R.emax = max(e);
R.psi_rms = sqrt(mean(ep.^2));
R.Fmean = mean(sum(abs(D(q, 17:19)), 2));
R.act = mean(D(q, 42) > 0.5);
R.res_mean = mean(hypot(D(q, 43), D(q, 44)));
R.n = sum(q);
end

function y = ternary(c, a, b)
if c, y = a; else, y = b; end
end

function restore(G0, To0)
assignin('base', 'G', G0);  assignin('base', 'To_Hold', To0);  assignin('base', 'Start_seg', 0);
end
