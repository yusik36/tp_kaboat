function [o, ob] = hold_obs(x, ref, ob, P)
%HOLD_OBS  정책 관측 (6x1, 대략 [-1 1] 로 정규화). Simulink Residual 블록과 같은 식
%   [ex/2, ey/2, vN/0.5, vE/0.5, iex/5, iey/5],  e = 목표 - 위치 (NED),
%   ie = 새는 적분 (시정수 P.tau_int) -> 꾸준한 바람을 정책이 알아챌 수 있게
ex = ref(1) - x(4);  ey = ref(2) - x(5);
u = x(1); v = x(2); psi = x(6);
vN = u*cos(psi) - v*sin(psi);
vE = u*sin(psi) + v*cos(psi);
ob.iex = ob.iex + P.Ts*(ex - ob.iex/P.tau_int);
ob.iey = ob.iey + P.Ts*(ey - ob.iey/P.tau_int);
o = [ex/2; ey/2; vN/0.5; vE/0.5; ob.iex/5; ob.iey/5];
o = max(min(o, 3), -3);
end
