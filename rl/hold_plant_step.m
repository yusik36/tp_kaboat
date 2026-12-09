function [s, info] = hold_plant_step(s, ref, a_res, d, P)
%HOLD_PLANT_STEP  위치유지 한 제어 주기(Ts_ctrl): PID(+residual) -> 추진기 -> 운동모델 + 바람
%   가산 F4 학습·오프라인 비교용. Simulink Control(simulink/add_control.m) 의 pos_mode = 1 계산과
%   운동모델(simulink/add_motion_model.m) 을 MATLAB 함수로 옮긴 것. 학습이 Simulink 보다 수십 배 빠름
%
%   s     상태 구조체: x = [u v r x_n y_n psi], Ix, Iy (속도 PI 적분 상태), vw (돌풍 성분)
%   ref   [x_ref y_ref psi_ref] (NED)
%   a_res residual [dX_N dY_E] [N]. PI 출력(북·동 힘)에 더함. 크기 제한은 부르는 쪽에서
%   d     외란: Vw 평균 풍속 [m/s], dir 바람이 불어 가는 방향 (NED, 북에서 시계) [rad],
%         K 돌풍 이득, tau 돌풍 시정수 [s], c = [cx cy cz] (VRX USVWind coeff_vector),
%         Fb = [F_N F_E] 느린 표류력 (파랑 표류 흉내) [N]
%   P     파라미터 구조체 (rl_hold_params.m)
%
%   바람 식은 vrx_gz/src/USVWind.cc 그대로:
%     vw <- vw + dt/tau*(-vw + K*sqrt(2*tau)/sqrt(dt)*randn),  V = Vw + vw
%     상대풍 R = V*dir - (세계 좌표 배 속도),  F_i = c_i*R_i*|R_i| (세계 축마다),  Nz = -2*cz*R_x*R_y (ENU)

Ts = P.Ts;
x = s.x;
% --- 12-09 sim-to-sim 보강 (가제보 RL 2회차 진동 뒤): 측정 잡음·추진기 지연을 넣을 수 있게 함
%     d.npos 위치 잡음 표준편차 [m] (시정수 1 s 로 걸러진 느린 잡음, GPS 흉내), d.nvel 속도 잡음 [m/s]
%     d.ndelay 추력 전달 지연 [제어 주기], d.tau_th 추진기 1차 지연 [s]. 없으면 0 (예전과 같음)
if ~isfield(d, 'npos'), d.npos = 0; end
if ~isfield(d, 'nvel'), d.nvel = 0; end
if ~isfield(d, 'ndelay'), d.ndelay = 0; end
if ~isfield(d, 'tau_th'), d.tau_th = 0; end
if ~isfield(s, 'nz'), s.nz = [0 0]; end
if ~isfield(s, 'Fa'), s.Fa = [0 0 0]; end
if ~isfield(s, 'buf') || size(s.buf, 1) ~= d.ndelay, s.buf = zeros(d.ndelay, 3); end
s.nz = s.nz + Ts/1.0*(-s.nz + d.npos*sqrt(2*1.0/Ts)*randn(1, 2));
xm = x;  xm(4:5) = x(4:5) + s.nz(:);  xm(1:2) = x(1:2) + d.nvel*randn(2, 1);
s.xm = xm;                                    % 제어기·정책이 보는 상태
u = xm(1); v = xm(2); r = xm(3); xn = xm(4); ye = xm(5); psi = xm(6);

% --- Outer: 위치 오차 -> NED 속도 지령 (크기 V_ned_max 로 묶음)
xd = P.Kp_ned*(ref(1) - xn);  yd = P.Kp_ned*(ref(2) - ye);
sp = hypot(xd, yd);
if sp > P.V_ned_max, xd = xd*P.V_ned_max/sp; yd = yd*P.V_ned_max/sp; end

% --- 되먹임 속도 NED
vx = u*cos(psi) - v*sin(psi);
vy = u*sin(psi) + v*cos(psi);

% --- 속도 PI (Simulink PID 블록: 이산, Forward Euler, 출력 포화, 역계산 안티와인드업)
[FN, s.Ix] = pi_step(xd - vx, s.Ix, P);
[FE, s.Iy] = pi_step(yd - vy, s.Iy, P);
FN = FN + a_res(1);
FE = FE + a_res(2);

% --- 선수 P-D
e = ref(3) - psi;  e = atan2(sin(e), cos(e));
N = P.Kp_psi*e - P.Kd_psi*r;
N = min(max(N, -P.Nmax), P.Nmax);

% --- 선체로 돌리고 배분 (W06 Alloc)
X =  FN*cos(psi) + FE*sin(psi);
Y = -FN*sin(psi) + FE*cos(psi);
FB = min(max(Y, -P.F_bow_max), P.F_bow_max);
M  = N - P.l_bow*FB;
FL = min(max(X/2 + M/(2*P.half_beam), -P.F_max), P.F_max);
FR = min(max(X/2 - M/(2*P.half_beam), -P.F_max), P.F_max);

% --- 추진기: 전달 지연 + 1차 지연
Fc = [FL FR FB];
if d.ndelay > 0
    s.buf = [s.buf; Fc];  Fc = s.buf(1, :);  s.buf(1, :) = [];
end
if d.tau_th > 0
    s.Fa = s.Fa + Ts/d.tau_th*(Fc - s.Fa);
else
    s.Fa = Fc;
end
FL = s.Fa(1);  FR = s.Fa(2);  FB = s.Fa(3);

% --- 돌풍 (제어 주기마다 한 번, USVWind 는 update_rate 마다)
if d.K > 0
    s.vw = s.vw + Ts/d.tau*(-s.vw + d.K*sqrt(2*d.tau)/sqrt(Ts)*randn);
else
    s.vw = 0;
end
V = d.Vw + s.vw;

% --- 운동방정식 RK4 (오프라인 모델은 ode4, 같은 Ts)
f = @(xx) eom(xx, FL, FR, FB, V, d, P);
k1 = f(x); k2 = f(x + Ts/2*k1); k3 = f(x + Ts/2*k2); k4 = f(x + Ts*k3);
x = x + Ts/6*(k1 + 2*k2 + 2*k3 + k4);
x(6) = atan2(sin(x(6)), cos(x(6)));
s.x = x;

info.F = [FL FR FB];
info.Fpid = [FN - a_res(1), FE - a_res(2)];
info.V = V;
end

function [y, I] = pi_step(e, I, P)
y_raw = P.Kp_vn*e + I;
y = min(max(y_raw, -P.F_pi_max), P.F_pi_max);
I = I + P.Ts*(P.Ki_vn*e + P.Kb*(y - y_raw));
end

function xdot = eom(x, FL, FR, FB, V, d, P)
u = x(1); v = x(2); r = x(3); psi = x(6);
c = cos(psi); s_ = sin(psi);
vN = u*c - v*s_;  vE = u*s_ + v*c;
% 바람 (세계 축마다 제곱). NED 북·동 = ENU y·x
RN = V*cos(d.dir) - vN;   RE = V*sin(d.dir) - vE;
WN = d.c(2)*RN*abs(RN) + d.Fb(1);
WE = d.c(1)*RE*abs(RE) + d.Fb(2);
Wz = 2*d.c(3)*RE*RN;               % ENU 의 -2*cz*Rx*Ry 를 NED(아래 방향 z) 로: 부호 뒤집힘
Xw =  WN*c + WE*s_;
Yw = -WN*s_ + WE*c;
X = FL + FR + Xw;  Y = FB + Yw;  N = (FL - FR)*P.half_beam + P.l_bow*FB + Wz;
Dx = (P.Xu + P.Xuu*abs(u))*u;  Dy = (P.Yv + P.Yvv*abs(v))*v;  Dn = (P.Nr + P.Nrr*abs(r))*r;
xdot = [(X - Dx)/P.m + v*r; (Y - Dy)/P.m - u*r; (N - Dn)/P.Izz; vN; vE; r];
end
