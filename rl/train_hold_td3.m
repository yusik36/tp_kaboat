%% train_hold_td3.m  가산 F4: 위치유지 residual 정책을 TD3 로 학습
%  환경: rl/hold_plant_step.m (Simulink Control + 운동모델 + VRX USVWind 식을 옮긴 것)
%  에피소드마다 바람(평균·돌풍·방향)·표류력·초기 오차·선수 지령을 무작위로 뽑음 (도메인 랜덤화)
%  결과: data/f4_agent.mat (agent, 학습 통계), data/f4_policy.mat (Simulink 블록용 가중치 W)
%  실행: R2024b 에서 tp_kaboat/rl 로 가서 train_hold_td3  (Reinforcement Learning Toolbox 필요, 학습할 때만)

here = fileparts(mfilename('fullpath'));
addpath(here);
P = rl_hold_params();
rng(7);

obsInfo = rlNumericSpec([6 1], 'LowerLimit', -3, 'UpperLimit', 3);
obsInfo.Name = 'hold_obs';
actInfo = rlNumericSpec([2 1], 'LowerLimit', -1, 'UpperLimit', 1);
actInfo.Name = 'residual';

env = rlFunctionEnv(obsInfo, actInfo, @(a, LS) hold_env_step(a, LS, P), @() hold_env_reset(P));

% --- 신경망: 작게 (Simulink 블록에서 손으로 계산) -----------------------------
nh = 64;
actorNet = dlnetwork([
    featureInputLayer(6, 'Name', 'obs')
    fullyConnectedLayer(nh, 'Name', 'fc1')
    reluLayer('Name', 'r1')
    fullyConnectedLayer(nh, 'Name', 'fc2')
    reluLayer('Name', 'r2')
    fullyConnectedLayer(2, 'Name', 'fc3')
    tanhLayer('Name', 'out')]);
actor = rlContinuousDeterministicActor(actorNet, obsInfo, actInfo);

critic = cell(1, 2);
for i = 1:2
    lg = layerGraph();
    lg = addLayers(lg, [featureInputLayer(6, 'Name', 'obs') concatenationLayer(1, 2, 'Name', 'cat') ...
                        fullyConnectedLayer(64, 'Name', 'c1') reluLayer('Name', 'cr1') ...
                        fullyConnectedLayer(64, 'Name', 'c2') reluLayer('Name', 'cr2') ...
                        fullyConnectedLayer(1, 'Name', 'q')]);
    lg = addLayers(lg, featureInputLayer(2, 'Name', 'act'));
    lg = connectLayers(lg, 'act', 'cat/in2');
    critic{i} = rlQValueFunction(dlnetwork(lg), obsInfo, actInfo, ...
                                 'ObservationInputNames', 'obs', 'ActionInputNames', 'act');
end

opt = rlTD3AgentOptions('SampleTime', P.Ts_agent, 'DiscountFactor', 0.98, ...
    'MiniBatchSize', 128, 'ExperienceBufferLength', 2e5, 'TargetSmoothFactor', 5e-3, ...
    'NumWarmStartSteps', 1500, 'MaxMiniBatchPerEpoch', 30);   % 판마다 경사 30 번 (기본 100 은 판당 25 s)
opt.ActorOptimizerOptions.LearnRate = 3e-4;
opt.CriticOptimizerOptions(1).LearnRate = 5e-4;
opt.CriticOptimizerOptions(2).LearnRate = 5e-4;
opt.CriticOptimizerOptions(1).GradientThreshold = 1;
opt.CriticOptimizerOptions(2).GradientThreshold = 1;
opt.ActorOptimizerOptions.GradientThreshold = 1;
opt.ExplorationModel.StandardDeviation = 0.2;
opt.ExplorationModel.StandardDeviationMin = 0.05;
opt.ExplorationModel.StandardDeviationDecayRate = 1e-5;
agent = rlTD3Agent(actor, [critic{1} critic{2}], opt);

if ~exist('n_ep', 'var'), n_ep = 3000; end     % 빠른 확인은 n_ep = 5; train_hold_td3
T_ep = 30;
trainOpts = rlTrainingOptions('MaxEpisodes', n_ep, 'MaxStepsPerEpisode', round(T_ep/P.Ts_agent), ...
    'ScoreAveragingWindowLength', 20, 'Plots', 'none', 'Verbose', true, 'StopTrainingCriteria', 'none');
t0 = tic;
stats = train(agent, env, trainOpts);
fprintf('학습 %.1f 분\n', toc(t0)/60);

% --- 저장 -------------------------------------------------------------------
dd = fullfile(here, '..', 'data');
save(fullfile(dd, 'f4_agent.mat'), 'agent', 'stats', 'P', 'n_ep', 'T_ep');
W = export_policy(agent);
save(fullfile(dd, 'f4_policy.mat'), 'W');
fprintf('저장: data/f4_agent.mat, data/f4_policy.mat\n');

function W = export_policy(agent)
% 배우 신경망 가중치 -> 구조체 (Simulink Residual 블록이 손으로 계산)
net = getModel(getActor(agent));
T = net.Learnables;
g = @(l, p) double(extractdata(T.Value{strcmp(T.Layer, l) & strcmp(T.Parameter, p)}));
W.W1 = g('fc1', 'Weights');  W.b1 = g('fc1', 'Bias');
W.W2 = g('fc2', 'Weights');  W.b2 = g('fc2', 'Bias');
W.W3 = g('fc3', 'Weights');  W.b3 = g('fc3', 'Bias');
end

function [o, LS] = hold_env_reset(P)
% 외란·초기 상태 무작위 (도메인 랜덤화). 5 판 중 1 판은 바람 없음 (기본 월드 성능을 지키려고)
if rand < 0.15
    Vw = 0; K = 0;
else
    Vw = 4 + 10*rand;  K = 1 + 4*rand;      % 돌풍 쪽에 무게 (PID 가 약한 곳)
end
d = struct('Vw', Vw, 'dir', 2*pi*rand, 'K', K, 'tau', 1 + 4*rand, ...
           'c', P.wind_c.*(0.7 + 0.6*rand(1, 3)), 'Fb', 20*(2*rand(1, 2) - 1), ...
           'npos', 0.04*rand, 'nvel', 0.02*rand, 'ndelay', randi([0 2]), 'tau_th', 0.3*rand);
% v3 (12-09): 범위를 가제보 수준으로 줄임 (v2 의 0~0.15 s + 0~0.5 s 는 학습이 안 됨)
% 12-09: 측정 잡음·추진기 지연을 무작위로 (가제보 기본 월드에서 지연 없는 모델로 배운 정책이 선수 진동을 일으킴)
ref = [0 0 pi*(2*rand - 1)];
r0 = sqrt(rand);  th = 2*pi*rand;            % 1 m 원 안 (residual 은 2 m 안에서 켜짐)
x0 = [0.3*(2*rand - 1); 0.2*(2*rand - 1); 0.05*(2*rand - 1); r0*cos(th); r0*sin(th); ref(3) + 0.3*(2*rand - 1)];
s = struct('x', x0, 'Ix', 0, 'Iy', 0, 'vw', 0, 'xm', x0);
% 꾸준한 바람이면 PI 적분이 이미 버티는 상태에서 시작하는 경우도 섞음
if rand < 0.5 && Vw > 0
    s.Ix = -P.wind_c(2)*(Vw*cos(d.dir))*abs(Vw*cos(d.dir));
    s.Iy = -P.wind_c(1)*(Vw*sin(d.dir))*abs(Vw*sin(d.dir));
end
ob = struct('iex', 0, 'iey', 0);
[o, ob] = hold_obs(s.xm, ref, ob, P);
LS = struct('s', s, 'd', d, 'ref', ref, 'ob', ob, 'k', 0, 'a_prev', [0 0], 'af', [0 0]);
end

function [o, r, done, LS] = hold_env_step(a, LS, P)
a = max(min(double(a(:)'), 1), -1);
a(~isfinite(a)) = 0;
every = round(P.Ts_agent/P.Ts);
e2 = 0;  v2 = 0;
for i = 1:every
    % 출력 저역필터 (tp_residual 과 같음, 시정수 P.tau_res). v3 부터 학습 루프 안에 둠
    if P.tau_res > 0, LS.af = LS.af + P.Ts/P.tau_res*(a - LS.af); else, LS.af = a; end
    LS.s = hold_plant_step(LS.s, LS.ref, P.res_max*LS.af, LS.d, P);
    [o, LS.ob] = hold_obs(LS.s.xm, LS.ref, LS.ob, P);
    x = LS.s.x;
    e2 = e2 + ((x(4) - LS.ref(1))^2 + (x(5) - LS.ref(2))^2)/every;
    v2 = v2 + (o(3)^2 + o(4)^2)*0.25/every;     % 속도^2 [m^2/s^2]
end
LS.k = LS.k + 1;
% 보상: 위치 오차(0.1 m 를 1 로) + 속도 + 보정력 크기·변화 벌점
r = -min(e2/0.01, 25) - min(0.3*v2/0.01, 10) - 0.02*sum(a.^2) - 1.0*sum((a - LS.a_prev).^2) - min(2*x(3)^2/0.01, 20);
%   12-09: 보정력 변화 벌점 0.05 -> 0.2, 선회 각속도 벌점 추가 (r 0.1 rad/s 를 2 로)
LS.a_prev = a;
done = sqrt(e2) > 4 || abs(x(3)) > 0.4 || any(~isfinite(x));   % 밀려나거나 크게 흔들리면 끝 (실제로는 감시가 끔)
if ~isfinite(r), r = -60; end
if done, r = r - 100; end
end
