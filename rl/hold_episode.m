function L = hold_episode(W, d, T, s0, ref, P, seed)
%HOLD_EPISODE  위치유지 한 판을 돌려 기록을 돌려줌 (오프라인 비교·검증용)
%   W       [] 이면 PID 단독, 아니면 배우 가중치 (data/f4_policy.mat).
%           정책 계산은 Simulink 와 같은 simulink/tp_residual.m 을 부름
%   d       외란 구조체 (hold_plant_step 참고),  T 길이 [s]
%   s0      초기 상태 x (6x1),  ref [x_ref y_ref psi_ref]
%   L       .t .x .e (위치오차 크기) .a (residual N) .F 추력 .rms .emax .Fmean .act (개입 비율)

if nargin >= 7 && ~isempty(seed), rng(seed); end
n = round(T/P.Ts);
s = struct('x', s0(:), 'Ix', 0, 'Iy', 0, 'vw', 0);
Gr = rl_gstruct(P);
on = ~isempty(W);
if ~on, W = struct('W1', 0, 'b1', 0, 'W2', 0, 'b2', 0, 'W3', 0, 'b3', 0); end
clear tp_residual
L.t = (1:n)'*P.Ts;  L.x = zeros(n, 6);  L.e = zeros(n, 1);  L.a = zeros(n, 2);  L.F = zeros(n, 3);
act = zeros(n, 1);
for k = 1:n
    if isfield(s, 'xm'), x = s.xm; else, x = s.x; end          % 제어기·정책이 보는 상태 (잡음 포함)
    [dN, dE, act(k)] = tp_residual(ref(1), ref(2), x(4), x(5), x(6), x(1), x(2), ref(3), x(3), double(on), W, Gr);
    [s, info] = hold_plant_step(s, ref, [dN dE], d, P);
    L.x(k, :) = s.x';
    L.e(k) = hypot(s.x(4) - ref(1), s.x(5) - ref(2));
    L.a(k, :) = [dN dE];
    L.F(k, :) = info.F;
end
L.rms = sqrt(mean(L.e.^2));
L.emax = max(L.e);
L.Fmean = mean(sum(abs(L.F), 2));
L.act = mean(act);
end
