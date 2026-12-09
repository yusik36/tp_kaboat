%% eval_hold_offline.m  가산 F4: 오프라인 비교표 (PID 단독 vs PID + residual)
%  같은 바람·같은 난수(seed)로 두 제어기를 돌려 위치유지 오차를 비교함
%  학습에 안 쓴 seed (1000 번대) 만 씀. 결과: docs/f4_offline_compare.md, logs/f4_offline_eval.mat
here = fileparts(mfilename('fullpath'));
addpath(here, fullfile(here, '..', 'simulink'));
P = rl_hold_params();
if ~exist('pol_file', 'var'), pol_file = 'f4_policy.mat'; end     % 다른 정책·필터로 비교할 때 미리 정함
if exist('tau_res', 'var'), P.tau_res = tau_res; end
if ~exist('res_max', 'var'), res_max = 60; end      % 배치 값 (setup.m G.res_max). 학습은 150
P.res_max = res_max;
if ~exist('out_md', 'var'), out_md = 'f4_offline_compare.md'; end
S = load(fullfile(here, '..', 'data', pol_file));  W = S.W;

% [평균 풍속 m/s, 돌풍 이득, 위치 잡음 m, 속도 잡음 m/s, 추력 전달 지연 주기, 추진기 지연 s]
cond = [ 0 0 0 0 0 0;  0 0 0.04 0.02 2 0.3;  12 4 0.04 0.02 2 0.3;  5 2 0 0 0 0;  8 2 0 0 0 0;  8 4 0 0 0 0; 12 2 0 0 0 0; 12 4 0 0 0 0; 14 5 0 0 0 0;
         0 0 0.05 0.02 3 0.5;  12 4 0.05 0.02 3 0.5];   % 아래 두 줄: 가제보 흉내 (잡음 + 지연)
n_seed = 10;  T = 90;
R = struct('Vw', {}, 'K', {}, 'pid', {}, 'rl', {});
for c = 1:size(cond, 1)
    rp = zeros(n_seed, 4);  rr = rp;
    for i = 1:n_seed
        sd = 1000 + 100*c + i;
        rng(sd);  dir = 2*pi*rand;  psi_r = pi*(2*rand - 1);  th = 2*pi*rand;
        d = struct('Vw', cond(c, 1), 'dir', dir, 'K', cond(c, 2), 'tau', 2, 'c', P.wind_c, 'Fb', [0 0], ...
                   'npos', cond(c, 3), 'nvel', cond(c, 4), 'ndelay', cond(c, 5), 'tau_th', cond(c, 6));
        ref = [0 0 psi_r];
        x0 = [0; 0; 0; 1.0*cos(th); 1.0*sin(th); psi_r];          % 1 m 떨어진 곳에서 멈춘 채 시작
        Lp = hold_episode([], d, T, x0, ref, P, sd);
        Lr = hold_episode(W,  d, T, x0, ref, P, sd);
        k0 = round(10/P.Ts);                                       % 처음 10 s (다가가기) 는 빼고 유지 오차만
        rp(i, :) = [sqrt(mean(Lp.e(k0:end).^2)), max(Lp.e(k0:end)), Lp.Fmean, Lp.rms];
        rr(i, :) = [sqrt(mean(Lr.e(k0:end).^2)), max(Lr.e(k0:end)), Lr.Fmean, Lr.rms];
    end
    R(c).Vw = cond(c, 1);  R(c).K = cond(c, 2);  R(c).lag = any(cond(c, 3:6));  R(c).pid = rp;  R(c).rl = rr;
end

lines = {'# F4 오프라인 비교: PID 단독 vs PID + residual RL', '', ...
    sprintf('- 생성: %s, `rl/eval_hold_offline.m`, 정책 `data/%s`, 출력 필터 시정수 %.1f s, 보정력 상한 %g N', datestr(now, 'yyyy-mm-dd HH:MM'), pol_file, P.tau_res, P.res_max), ...
    sprintf('- 조건마다 %d 판 (바람 방향·선수 지령·출발 방향 무작위, 학습에 안 쓴 seed), 판마다 %d s, 1 m 떨어져 멈춘 채 시작', n_seed, T), ...
    '- 바람 식과 계수는 VRX `USVWind` (coeff 0.5 0.5 0.33, 돌풍 시정수 2 s). RMS·최대는 처음 10 s 를 뺀 유지 구간', ...
    '- 추력 = |FL|+|FR|+|FB| 평균 [N]', '', ...
    '- 지연·잡음: 앞 두 행(2·3행) = 가제보 수준 (위치 잡음 0.04 m, 속도 0.02 m/s, 전달 지연 0.1 s, 추진기 1차 지연 0.3 s), 마지막 두 행 = 더 센 조건 (0.05 m, 0.15 s, 0.5 s; v3 학습 범위 밖)', '', ...
    '| 풍속 m/s | 돌풍 이득 | 지연·잡음 | PID RMS m | RL RMS m | 변화 % | PID 최대 m | RL 최대 m | PID 추력 N | RL 추력 N |', ...
    '|---|---|---|---|---|---|---|---|---|---|'};
for c = 1:numel(R)
    mp = mean(R(c).pid, 1);  mr = mean(R(c).rl, 1);
    lines{end+1} = sprintf('| %g | %g | %s | %.3f | %.3f | %+.0f | %.3f | %.3f | %.0f | %.0f |', R(c).Vw, R(c).K, ternary(R(c).lag, '있음', '-'), ...
        mp(1), mr(1), 100*(mr(1) - mp(1))/max(mp(1), 1e-6), mp(2), mr(2), mp(3), mr(3)); %#ok<SAGROW>
end
txt = strjoin(lines, newline);
disp(txt);
fid = fopen(fullfile(here, '..', 'docs', out_md), 'w', 'n', 'UTF-8');
fprintf(fid, '%s\n', txt);  fclose(fid);
save(fullfile(here, '..', 'logs', 'f4_offline_eval.mat'), 'R', 'cond', 'n_seed', 'T');

function y = ternary(c, a, b)
if c, y = a; else, y = b; end
end
