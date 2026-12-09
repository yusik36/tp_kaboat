function P = rl_hold_params()
%RL_HOLD_PARAMS  가산 F4 위치유지 학습·비교에 쓰는 값. 제어·운동모델 값은 setup.m 과 같게 둠
%   setup.m 을 바꾸면 여기도 맞출 것 (rl/check_plant_vs_simulink.m 이 둘을 대조함)

P.Ts = 0.05;                     % Ts_ctrl
P.Kp_ned = 0.4;  P.V_ned_max = 0.6;
P.Kp_vn = 300;   P.Ki_vn = 100;  P.Kb = P.Ki_vn/P.Kp_vn;
P.Kp_psi = 400;  P.Kd_psi = 200;
P.half_beam = 1.027135;  P.l_bow = 0.75;
P.F_max = 500;   P.F_bow_max = 250;
P.F_pi_max = 2*P.F_max;
P.Nmax = 2*P.F_max*P.half_beam + P.F_bow_max*P.l_bow;
P.m = 226.5;  P.Izz = 653;
P.Xu = 100;  P.Xuu = 150;  P.Yv = 100;  P.Yvv = 100;  P.Nr = 800;  P.Nrr = 800;

% residual
P.res_max  = 150;      % 북·동 보정력 한계 [N] (PI 출력 한계 1000 N 의 15 %)
P.Ts_agent = 0.1;      % 정책 주기 [s] (제어 2 주기마다, 사이는 같은 값 유지)
P.tau_int  = 10;       % 관측에 넣는 새는 적분 시정수 [s]
P.psi_off  = 5*pi/180;  % 안전 감시: 선수 오차 [rad] (setup.m 과 같게)
P.r_off    = 0.1;      % 안전 감시: 선회 각속도 [rad/s]
P.T_off    = 3;        % 걸리면 끄는 시간 [s]
P.tau_res  = 0.5;      % residual 출력 저역필터 시정수 [s] (v3 부터. v1·v2 는 0 으로 학습)
P.R_on     = 2.0;      % 목표점에서 이 안일 때만 residual 개입 [m] (다가가는 동안은 PID 만)

% 외란 월드 (가제보 tools/wind_world 와 같은 값). VRX stationkeeping 월드의 coeff_vector 를 씀
P.wind_c = [0.5 0.5 0.33];
end
