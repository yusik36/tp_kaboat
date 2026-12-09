function [dN, dE, act] = tp_residual(x_ref, y_ref, x_n, y_n, psi, u, v, psi_ref, r, on, W, G)
%TP_RESIDUAL  가산 F4: 위치유지 residual RL 정책 (학습한 배우 신경망을 손으로 계산)
%   Control 의 속도 PI 출력(북·동 힘)에 더할 보정력 dN, dE [N] 를 냄. act = 1 이면 정책이 개입 중
%   on   = 1 일 때만 계산 (build_mission 의 RLGate: Hold 모드 2·11, GCS [RL] 버튼, G.use_rl)
%   목표점에서 G.R_on 밖이면 0 (다가가는 동안은 PID 만. 학습도 이 범위 안에서만 함)
%   정책은 G.Ts_agent 마다 한 번 계산하고 사이에는 같은 값을 유지 (학습 환경과 같게)
%   W    배우 가중치 (data/f4_policy.mat, rl/train_hold_td3.m 이 만듦). 구조: 6-64-64-2, ReLU, tanh
%   관측 식은 rl/hold_obs.m 과 같음 (바꾸면 둘 다 바꾸고 다시 학습)
%   안전 감시 (12-09, 가제보 기본 월드 2회차 선수 진동 뒤): 선수 오차 > G.psi_off(5°) 또는 |r| > G.r_off(0.1 rad/s) 이면
%   G.T_off 초 동안 끄고 PID 만 돎. 정책이 학습 모델과 다른 곳(지연·잡음)에서 루프를 흔들 때 되돌리는 장치
%#codegen
persistent iex iey k aN aE off_t fN fE
if isempty(iex), iex = 0; iey = 0; k = 0; aN = 0; aE = 0; off_t = 0; fN = 0; fE = 0; end

ex = x_ref - x_n;  ey = y_ref - y_n;
epsi = abs(atan2(sin(psi_ref - psi), cos(psi_ref - psi)));
if epsi > G.psi_off || abs(r) > G.r_off, off_t = G.T_off; end
if off_t > 0, off_t = off_t - G.Ts; end
if on < 0.5 || sqrt(ex^2 + ey^2) > G.R_on || off_t > 0
    iex = 0; iey = 0; k = 0; aN = 0; aE = 0; fN = 0; fE = 0;
    dN = 0; dE = 0; act = 0;
    return
end
vN = u*cos(psi) - v*sin(psi);
vE = u*sin(psi) + v*cos(psi);
iex = iex + G.Ts*(ex - iex/G.tau_int);
iey = iey + G.Ts*(ey - iey/G.tau_int);
if k == 0
    o = [ex/2; ey/2; vN/0.5; vE/0.5; iex/5; iey/5];
    o = min(max(o, -3), 3);
    h1 = max(W.W1*o + W.b1, 0);
    h2 = max(W.W2*h1 + W.b2, 0);
    y  = tanh(W.W3*h2 + W.b3);
    aN = G.res_max*y(1);  aE = G.res_max*y(2);
end
k = k + 1;  if k >= round(G.Ts_agent/G.Ts), k = 0; end
% 12-09: 출력 1차 저역필터 (시정수 G.tau_res). 정책의 빠른 떨림이 추진기 지연 루프를 흔들지 못하게 함
if G.tau_res > 0
    fN = fN + G.Ts/G.tau_res*(aN - fN);  fE = fE + G.Ts/G.tau_res*(aE - fE);
else
    fN = aN;  fE = aE;
end
dN = fN;  dE = fE;  act = 1;
end
