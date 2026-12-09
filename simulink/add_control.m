function ss = add_control(m, pos)
%ADD_CONTROL  Control 부시스템: 지령 -> 추력 FL FR FB
%
%   입력 포트 (Guidance 가 냄)
%     1 x_ref  2 y_ref      위치 지령 (NED) [m]          pos_mode = 1 일 때 씀
%     3 xd_ff  4 yd_ff      속도 지령 (NED) [m/s]        pos_mode = 0 일 때 씀
%     5 psi_ref             선수각 지령 (NED) [rad]
%     6 pos_mode            1 = 위치 유지·이동, 0 = 속도 추종 (게이트·선회·회피)
%     7 rl_on               가산 F4: 1 이면 residual RL 보정력을 속도 PI 출력에 더함 (build_mission 의 RLGate)
%   입력 태그 (Navigation): x_n y_n psi u v r
%   출력 포트: 1 FL  2 FR  3 FB [N]
%   출력 태그 (플롯·로그용): u_cmd v_cmd xd_cmd yd_cmd tauX tauY tauN rl_dN rl_dE rl_act
%
%   구조 (강의 W06_8_ned 의 OuterLoop + InnerLoop)
%     Outer  위치 mode: Kp_ned*(위치 오차), 크기를 V_ned_max 로 묶음 / 추종 mode: 받은 속도 그대로
%     Inner  NED 속도 PI (역계산 안티와인드업) -> 북·동 힘 -> 선체로 회전 -> X, Y
%            선수각 P-D -> N,  Alloc -> FL FR FB
%   한 안쪽 고리로 모든 mode 를 돌림. mode 마다 바뀌는 것은 속도 지령을 누가 내느냐뿐

ss = [m '/Control'];
add_block('built-in/Subsystem', ss, 'Position', pos);
ins = {'x_ref','y_ref','xd_ff','yd_ff','psi_ref','pos_mode','rl_on'};
for i = 1:numel(ins)
    add_block('simulink/Sources/In1', [ss '/' ins{i}], 'Port', num2str(i), ...
              'Position', [30 40+(i-1)*60 60 55+(i-1)*60]);
end
nav = {'x_n','y_n','psi','u','v','r'};
for i = 1:numel(nav)
    add_block('simulink/Signal Routing/From', [ss '/Fr_' nav{i}], 'GotoTag', nav{i}, ...
              'Position', [30 440+(i-1)*50 90 460+(i-1)*50]);
end

% --- Outer: 속도 지령 고르기 ---------------------------------------------
fcn(ss, 'Outer', [200 40 360 400], strjoin({
'function [xd_cmd, yd_cmd] = Outer(x_ref, y_ref, xd_ff, yd_ff, pos_mode, x_n, y_n, Kp, vmax)'
'%#codegen'
'% 위치 mode: 위치 오차에 비례한 속도, 크기를 vmax 로 묶음 (축마다 자르면 비스듬할 때 sqrt(2) 배)'
'% 추종 mode: Guidance 가 준 속도 그대로'
'if pos_mode > 0.5'
'    xd = Kp*(x_ref - x_n);  yd = Kp*(y_ref - y_n);'
'    s = sqrt(xd^2 + yd^2);'
'    if s > vmax, xd = xd*vmax/s; yd = yd*vmax/s; end'
'    xd_cmd = xd;  yd_cmd = yd;'
'else'
'    xd_cmd = xd_ff;  yd_cmd = yd_ff;'
'end'
}, newline));
cst(ss, 'Kp_ned', [120 360 170 380]);
cst(ss, 'V_ned_max', [120 400 170 420]);
L(ss, 'x_ref/1', 'Outer/1');  L(ss, 'y_ref/1', 'Outer/2');
L(ss, 'xd_ff/1', 'Outer/3');  L(ss, 'yd_ff/1', 'Outer/4');
L(ss, 'pos_mode/1', 'Outer/5');
L(ss, 'Fr_x_n/1', 'Outer/6'); L(ss, 'Fr_y_n/1', 'Outer/7');
L(ss, 'Kp_ned/1', 'Outer/8'); L(ss, 'V_ned_max/1', 'Outer/9');

% --- 되먹임 속도를 NED 로 -------------------------------------------------
fcn(ss, 'ToNED', [200 460 330 560], strjoin({
'function [xd, yd] = ToNED(u, v, psi)'
'%#codegen'
'xd = u*cos(psi) - v*sin(psi);'
'yd = u*sin(psi) + v*cos(psi);'
}, newline));
L(ss, 'Fr_u/1', 'ToNED/1');  L(ss, 'Fr_v/1', 'ToNED/2');  L(ss, 'Fr_psi/1', 'ToNED/3');

% --- 속도 PI (북·동) -------------------------------------------------------
add_block('simulink/Math Operations/Sum', [ss '/ErrXd'], 'Inputs', '+-', 'Position', [420 60 440 80]);
add_block('simulink/Math Operations/Sum', [ss '/ErrYd'], 'Inputs', '+-', 'Position', [420 160 440 180]);
L(ss, 'Outer/1', 'ErrXd/1');  L(ss, 'ToNED/1', 'ErrXd/2');
L(ss, 'Outer/2', 'ErrYd/1');  L(ss, 'ToNED/2', 'ErrYd/2');
pid(ss, 'PI_xd', [480 50 560 90]);
pid(ss, 'PI_yd', [480 150 560 190]);
L(ss, 'ErrXd/1', 'PI_xd/1');  L(ss, 'ErrYd/1', 'PI_yd/1');

% --- 선수각 P-D --------------------------------------------------------------
fcn(ss, 'Heading', [420 260 560 360], strjoin({
'function N = Heading(psi_ref, psi, r, Kp, Kd, Nmax)'
'%#codegen'
'e = psi_ref - psi;  e = atan2(sin(e), cos(e));   % ssa: -pi..pi'
'N = Kp*e - Kd*r;'
'if N >  Nmax, N =  Nmax; end'
'if N < -Nmax, N = -Nmax; end'
}, newline));
cst(ss, 'Kp_psi', [330 600 380 620]);
cst(ss, 'Kd_psi', [330 640 380 660]);
add_block('simulink/Sources/Constant', [ss '/Nmax'], 'Value', '2*F_max*half_beam + F_bow_max*l_bow', ...
          'Position', [330 680 380 700]);
L(ss, 'psi_ref/1', 'Heading/1');  L(ss, 'Fr_psi/1', 'Heading/2');  L(ss, 'Fr_r/1', 'Heading/3');
L(ss, 'Kp_psi/1', 'Heading/4');   L(ss, 'Kd_psi/1', 'Heading/5');  L(ss, 'Nmax/1', 'Heading/6');

% --- 선체로 돌리고 배분 ------------------------------------------------------
fcn(ss, 'ToBody', [620 50 740 190], strjoin({
'function [X, Y] = ToBody(X_N, Y_E, psi)'
'%#codegen'
'X =  X_N*cos(psi) + Y_E*sin(psi);'
'Y = -X_N*sin(psi) + Y_E*cos(psi);'
}, newline));
% --- 가산 F4: residual RL (simulink/tp_residual.m, 가중치 F4W = data/f4_policy.mat) -------------
%     PI 가 낸 북·동 힘에 정책 보정력을 더함. 크기 G.res_max 로 묶여 있어 정책이 이상해도 PID 가 받침
add_block('simulink/User-Defined Functions/MATLAB Function', [ss '/Residual'], 'Position', [480 760 620 940]);
em = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', [ss '/Residual']);
em.Script = strjoin({
'function [dN, dE, act] = Residual(x_ref, y_ref, x_n, y_n, psi, u, v, psi_ref, r, on, F4W, G)'
'[dN, dE, act] = tp_residual(x_ref, y_ref, x_n, y_n, psi, u, v, psi_ref, r, on, F4W, G);'
}, newline);
em.ChartUpdate = 'DISCRETE';  em.SampleTime = 'Ts_ctrl';
for pn = {'F4W', 'G'}                                    % 작업공간의 F4W (setup.m), G
    d = em.find('-isa', 'Stateflow.Data', 'Name', pn{1});  d.Scope = 'Parameter';  d.Tunable = false;
end
L(ss, 'x_ref/1', 'Residual/1');  L(ss, 'y_ref/1', 'Residual/2');
L(ss, 'Fr_x_n/1', 'Residual/3'); L(ss, 'Fr_y_n/1', 'Residual/4');  L(ss, 'Fr_psi/1', 'Residual/5');
L(ss, 'Fr_u/1', 'Residual/6');   L(ss, 'Fr_v/1', 'Residual/7');
L(ss, 'psi_ref/1', 'Residual/8'); L(ss, 'Fr_r/1', 'Residual/9');   L(ss, 'rl_on/1', 'Residual/10');
add_block('simulink/Math Operations/Sum', [ss '/AddN'], 'Inputs', '++', 'Position', [585 60 600 80]);
add_block('simulink/Math Operations/Sum', [ss '/AddE'], 'Inputs', '++', 'Position', [585 160 600 180]);
L(ss, 'PI_xd/1', 'AddN/1');  L(ss, 'Residual/1', 'AddN/2');
L(ss, 'PI_yd/1', 'AddE/1');  L(ss, 'Residual/2', 'AddE/2');
L(ss, 'AddN/1', 'ToBody/1');  L(ss, 'AddE/1', 'ToBody/2');  L(ss, 'Fr_psi/1', 'ToBody/3');

fcn(ss, 'Alloc', [820 50 960 260], strjoin({
'function [FL, FR, FB] = Alloc(X, Y, N, p)'
'%#codegen'
'% X = FL + FR,  Y = FB,  N = (FL - FR)*b + l3*FB   (강의 W06 Alloc)'
'% 선수추진기가 횡력을 내면 딸려 오는 요 모멘트 l3*FB 를 좌·우가 되받음'
'b = p(1);  l3 = p(2);  Fmax = p(3);  Fbmax = p(4);'
'FB = min(max(Y, -Fbmax), Fbmax);'
'M  = N - l3*FB;'
'FL = min(max(X/2 + M/(2*b), -Fmax), Fmax);'
'FR = min(max(X/2 - M/(2*b), -Fmax), Fmax);'
}, newline));
cst(ss, 'alloc_prm', [700 300 760 320]);
L(ss, 'ToBody/1', 'Alloc/1');  L(ss, 'ToBody/2', 'Alloc/2');
L(ss, 'Heading/1', 'Alloc/3');  L(ss, 'alloc_prm/1', 'Alloc/4');
outs = {'FL','FR','FB'};
for i = 1:3
    add_block('simulink/Sinks/Out1', [ss '/' outs{i}], 'Port', num2str(i), ...
              'Position', [1040 60+(i-1)*70 1070 75+(i-1)*70]);
    L(ss, sprintf('Alloc/%d', i), [outs{i} '/1']);
end

% --- 플롯·로그용 태그 --------------------------------------------------------
fcn(ss, 'CmdBody', [620 400 740 500], strjoin({
'function [u_cmd, v_cmd] = CmdBody(xd_cmd, yd_cmd, psi)'
'%#codegen'
'% NED 속도 지령을 선체로 돌린 것 = D5 · D6 플롯의 u_cmd · v_cmd'
'u_cmd =  xd_cmd*cos(psi) + yd_cmd*sin(psi);'
'v_cmd = -xd_cmd*sin(psi) + yd_cmd*cos(psi);'
}, newline));
L(ss, 'Outer/1', 'CmdBody/1');  L(ss, 'Outer/2', 'CmdBody/2');  L(ss, 'Fr_psi/1', 'CmdBody/3');
gto(ss, 'u_cmd', 'CmdBody/1', [800 400]);
gto(ss, 'v_cmd', 'CmdBody/2', [800 450]);
gto(ss, 'xd_cmd', 'Outer/1', [420 420]);
gto(ss, 'yd_cmd', 'Outer/2', [420 470]);
gto(ss, 'tauX', 'ToBody/1', [800 520]);
gto(ss, 'tauY', 'ToBody/2', [800 570]);
gto(ss, 'tauN', 'Heading/1', [800 620]);
gto(ss, 'rl_dN', 'Residual/1', [700 760]);
gto(ss, 'rl_dE', 'Residual/2', [700 810]);
gto(ss, 'rl_act', 'Residual/3', [700 860]);
end

function fcn(ss, name, p, code)
add_block('simulink/User-Defined Functions/MATLAB Function', [ss '/' name], 'Position', p);
rt = sfroot;
em = rt.find('-isa', 'Stateflow.EMChart', 'Path', [ss '/' name]);
em.Script = code;
end

function cst(ss, v, p)
add_block('simulink/Sources/Constant', [ss '/' v], 'Value', v, 'Position', p);
end

function pid(ss, name, p)
add_block('slpidlib/PID Controller', [ss '/' name], 'Position', p);
set_param([ss '/' name], 'Controller', 'PI', 'TimeDomain', 'Discrete-time', 'SampleTime', 'Ts_ctrl', ...
          'P', 'Kp_vn', 'I', 'Ki_vn', 'LimitOutput', 'on', ...
          'UpperSaturationLimit', '2*F_max', 'LowerSaturationLimit', '-2*F_max', ...
          'AntiWindupMode', 'back-calculation', 'Kb', 'Kb');
end

function gto(ss, tag, src, xy)
add_block('simulink/Signal Routing/Goto', [ss '/Go_' tag], 'GotoTag', tag, 'TagVisibility', 'global', ...
          'Position', [xy(1) xy(2) xy(1)+70 xy(2)+20]);
L(ss, src, ['Go_' tag '/1']);
end

function L(ss, a, b)
add_line(ss, a, b, 'autorouting', 'on');
end
