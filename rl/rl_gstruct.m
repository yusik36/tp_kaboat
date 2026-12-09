function Gr = rl_gstruct(P)
%RL_GSTRUCT  tp_residual 이 G 에서 읽는 칸만 담은 구조체 (setup.m 의 G 와 같은 이름·값)
Gr.R_on = P.R_on;  Gr.Ts = P.Ts;  Gr.tau_int = P.tau_int;
Gr.res_max = P.res_max;  Gr.Ts_agent = P.Ts_agent;
Gr.psi_off = P.psi_off;  Gr.r_off = P.r_off;  Gr.T_off = P.T_off;  Gr.tau_res = P.tau_res;
end
