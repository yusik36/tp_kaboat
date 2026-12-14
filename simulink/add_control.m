function ss = add_control(m, pos)
%ADD_CONTROL  Control 부시스템: 지령 -> 추력 FL FR FB
%
%   입력 포트 (Guidance 가 냄)
%     1 x_ref  2 y_ref      위치 지령 (NED) [m]          pos_mode = 1 일 때 씀
%     3 xd_ff  4 yd_ff      속도 지령 (NED) [m/s]        pos_mode = 0 일 때 씀
%     5 psi_ref             선수각 지령 (NED) [rad]
%     6 pos_mode            1 = 위치 유지·이동, 0 = 속도 추종 (게이트·선회·회피)
%     7 rl_on               가산 F4: 1 이면 residual RL 보정력을 속도 PI 출력에 더함 (build_mission 의 RLGate)
%     8 psi_ff              선수 앞당김 [rad] (탐색 선회의 적분 앞먹임, pos_mode 0 일 때만 더함. 12-12)
%   입력 태그 (Navigation): x_n y_n psi u v r
%   출력 포트: 1 FL  2 FR  3 FB [N]
%   출력 태그 (플롯·로그용): u_cmd v_cmd xd_cmd yd_cmd tauX tauY tauN rl_dN rl_dE rl_act
%
%   구조 (강의 W06_8_ned 의 OuterLoop + InnerLoop)
%     Outer  위치 mode: Kp_ned*(위치 오차), 크기를 V_ned_max 로 묶음 / 추종 mode: 받은 속도 그대로
%     Inner  NED 속도 PI (역계산 안티와인드업) -> 북·동 힘 -> 선체로 회전 -> X, Y
%            선수각 P-D -> N,  Alloc -> FL FR FB
%   한 안쪽 고리로 모든 mode 를 돌림. mode 마다 바뀌는 것은 속도 지령을 누가 내느냐뿐
%
%   12-12 (D5): 속도 지령의 변화를 a_cmd_max 로 묶어 배가 따라갈 수 있는 지령으로 만듦.
%     추종 mode 에서는 그 지령의 미분(가속도, 선회 중이면 구심 가속도)에 m_ff 를 곱해 힘 앞먹임으로 더함.
%     예전에는 선회 구심력을 속도 PI 가 오차로 만들어서 u_cmd 와 u 가 0.3 m/s 벌어졌음

ss = [m '/Control'];
add_block('built-in/Subsystem', ss, 'Position', pos);
ins = {'x_ref','y_ref','xd_ff','yd_ff','psi_ref','pos_mode','rl_on','psi_ff'};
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
'function [xd_cmd, yd_cmd, ax_ff, ay_ff] = Outer(x_ref, y_ref, xd_ff, yd_ff, pos_mode, x_n, y_n, Kp, vmax, amax, Ts)'
'%#codegen'
'% 위치 mode: 위치 오차에 비례한 속도, 크기를 vmax 로 묶음 (축마다 자르면 비스듬할 때 sqrt(2) 배)'
'% 추종 mode: Guidance 가 준 속도 그대로'
'% 12-12: 지령 변화를 amax [m/s^2] 로 묶음. 추종 mode 에서는 묶인 지령의 미분(0.3 s 저역)을 가속도 앞먹임으로 냄'
'persistent px py axf ayf'
'if isempty(px), px = 0; py = 0; axf = 0; ayf = 0; end'
'if pos_mode > 0.5'
'    xd = Kp*(x_ref - x_n);  yd = Kp*(y_ref - y_n);'
'    s = sqrt(xd^2 + yd^2);'
'    if s > vmax, xd = xd*vmax/s; yd = yd*vmax/s; end'
'else'
'    xd = xd_ff;  yd = yd_ff;'
'end'
'% 크기와 방향을 따로 묶음 (벡터째 묶으면 방향이 바뀔 때 두 벡터 사이를 직선으로 이어 속력이 움푹 줄어듦)'
'sp = sqrt(px^2 + py^2);  sd = sqrt(xd^2 + yd^2);'
'sn = sp + min(max(sd - sp, -amax*Ts), amax*Ts);'
'if sd < 1e-6'
'    hn = atan2(py, px);'
'elseif sp < 1e-6'
'    hn = atan2(yd, xd);'
'else'
'    dh = atan2(sin(atan2(yd, xd) - atan2(py, px)), cos(atan2(yd, xd) - atan2(py, px)));'
'    wl = amax*Ts / max(sp, 0.3);   % 같은 가속도에 해당하는 회전 [rad/step]'
'    hn = atan2(py, px) + min(max(dh, -wl), wl);'
'end'
'xd_cmd = sn*cos(hn);  yd_cmd = sn*sin(hn);'
'if pos_mode > 0.5, xd_cmd = xd; yd_cmd = yd; end   % 위치 mode 는 묶지 않음 (유지·도킹 수렴을 예전 그대로)'
'dx = xd_cmd - px;  dy = yd_cmd - py;'
'axf = axf + (Ts/0.3)*(dx/Ts - axf);  ayf = ayf + (Ts/0.3)*(dy/Ts - ayf);'
'px = xd_cmd;  py = yd_cmd;'
'if pos_mode > 0.5'
'    ax_ff = 0;  ay_ff = 0;      % 위치 mode 에서는 앞먹임 없음 (위치 고리 감쇠를 바꾸지 않게)'
'else'
'    ax_ff = axf;  ay_ff = ayf;'
'end'
}, newline));
em = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', [ss '/Outer']);
em.ChartUpdate = 'DISCRETE';  em.SampleTime = 'Ts_ctrl';
cst(ss, 'Kp_ned', [120 360 170 380]);
cst(ss, 'V_ned_max', [120 400 170 420]);
cst(ss, 'a_cmd_max', [120 440 170 460]);
cst(ss, 'Ts_ctrl', [120 480 170 500]);
L(ss, 'x_ref/1', 'Outer/1');  L(ss, 'y_ref/1', 'Outer/2');
L(ss, 'xd_ff/1', 'Outer/3');  L(ss, 'yd_ff/1', 'Outer/4');
L(ss, 'pos_mode/1', 'Outer/5');
L(ss, 'Fr_x_n/1', 'Outer/6'); L(ss, 'Fr_y_n/1', 'Outer/7');
L(ss, 'Kp_ned/1', 'Outer/8'); L(ss, 'V_ned_max/1', 'Outer/9');
L(ss, 'a_cmd_max/1', 'Outer/10'); L(ss, 'Ts_ctrl/1', 'Outer/11');

% --- 되먹임 속도를 NED 로 -------------------------------------------------
fcn(ss, 'ToNED', [200 460 330 560], strjoin({
'function [xd, yd] = ToNED(u, v, psi)'
'%#codegen'
'xd = u*cos(psi) - v*sin(psi);'
'yd = u*sin(psi) + v*cos(psi);'
}, newline));
L(ss, 'Fr_u/1', 'ToNED/1');  L(ss, 'Fr_v/1', 'ToNED/2');  L(ss, 'Fr_psi/1', 'ToNED/3');

% --- 속도 PI (북·동) -------------------------------------------------------
add_block('simulink/Math Operations/Sum', [ss '/ErrXd'], 'Inputs', '-+|', 'Position', [420 60 440 80]);
add_block('simulink/Math Operations/Sum', [ss '/ErrYd'], 'Inputs', '-+|', 'Position', [420 160 440 180]);
% 12-14: 선 정리용 포트 순서 (-: 위에서 들어오는 측정, +: 왼쪽 지령). 값은 지령 - 측정 그대로
L(ss, 'ToNED/1', 'ErrXd/1');  L(ss, 'Outer/1', 'ErrXd/2');
L(ss, 'ToNED/2', 'ErrYd/1');  L(ss, 'Outer/2', 'ErrYd/2');
pid(ss, 'PI_xd', [480 50 560 90]);
pid(ss, 'PI_yd', [480 150 560 190]);
L(ss, 'ErrXd/1', 'PI_xd/1');  L(ss, 'ErrYd/1', 'PI_yd/1');

% --- 선수각 P-D --------------------------------------------------------------
fcn(ss, 'Heading', [420 260 560 360], strjoin({
'function N = Heading(psi_ref, psi, r, Kp, Kd, Nmax, psi_ff, pos_mode)'
'%#codegen'
'e = psi_ref - psi;  e = atan2(sin(e), cos(e));   % ssa: -pi..pi'
'% 12-12: 탐색 선회 중 Guidance 가 적분해 둔 앞당김 (돌면서 생기는 정상상태 뒤처짐을 메움). 추종 mode 만'
'if pos_mode < 0.5, e = e + psi_ff; end'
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
L(ss, 'psi_ff/1', 'Heading/7');    L(ss, 'pos_mode/1', 'Heading/8');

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
add_block('simulink/Math Operations/Sum', [ss '/AddN'], 'Inputs', '+++', 'Position', [585 55 600 85]);
add_block('simulink/Math Operations/Sum', [ss '/AddE'], 'Inputs', '+++', 'Position', [585 155 600 185]);
L(ss, 'PI_xd/1', 'AddN/1');  L(ss, 'Residual/1', 'AddN/3');   % 12-14: 2번은 앞먹임, 3번은 residual (선 정리)
L(ss, 'PI_yd/1', 'AddE/1');  L(ss, 'Residual/2', 'AddE/3');
% 12-12 (D5): 가속도 앞먹임 m_ff * a (추종 mode 만, Outer 가 냄)
add_block('simulink/Math Operations/Gain', [ss '/FF_N'], 'Gain', 'm_ff', 'Position', [480 110 520 130]);
add_block('simulink/Math Operations/Gain', [ss '/FF_E'], 'Gain', 'm_ff', 'Position', [480 210 520 230]);
L(ss, 'Outer/3', 'FF_N/1');  L(ss, 'Outer/4', 'FF_E/1');
L(ss, 'FF_N/1', 'AddN/2');   L(ss, 'FF_E/1', 'AddE/2');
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
% 12-14: 기록용이라 Outer 출력선 대신 xd_cmd·yd_cmd 태그로 받음 (값은 같음, 선 정리)
add_block('simulink/Signal Routing/From', [ss '/Fr_xd_cmd'], 'GotoTag', 'xd_cmd', 'Position', [520 400 580 420]);
add_block('simulink/Signal Routing/From', [ss '/Fr_yd_cmd'], 'GotoTag', 'yd_cmd', 'Position', [520 440 580 460]);
L(ss, 'Fr_xd_cmd/1', 'CmdBody/1');  L(ss, 'Fr_yd_cmd/1', 'CmdBody/2');  L(ss, 'Fr_psi/1', 'CmdBody/3');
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

% 12-14: From 하나가 여러 블록으로 갈라지면 받는 블록마다 From 을 따로 둠 (선 정리, 값은 같음)
F = find_system(ss, 'SearchDepth', 1, 'BlockType', 'From');
for i = 1:numel(F)
    ph = get_param(F{i}, 'PortHandles');
    ln = get_param(ph.Outport, 'Line');
    if ln == -1, continue; end
    d = get_param(ln, 'DstPortHandle');  d = d(d ~= -1);
    if numel(d) < 2, continue; end
    delete_line(ln);
    add_line(ss, ph.Outport, d(1), 'autorouting', 'on');
    for j = 2:numel(d)
        nb = sprintf('%s_%d', F{i}, j);
        add_block('simulink/Signal Routing/From', nb, 'GotoTag', get_param(F{i}, 'GotoTag'), ...
                  'Position', get_param(F{i}, 'Position') + [0 25*j 0 25*j]);
        p2 = get_param(nb, 'PortHandles');
        add_line(ss, p2.Outport, d(j), 'autorouting', 'on');
    end
end

% 12-14: 입력 포트도 여러 블록으로 갈라지면 포트 옆에 local Goto 를 두고 받는 블록마다 From
%        (최상위에 같은 이름의 global Goto 가 있어서 local 로 둠)
P = find_system(ss, 'SearchDepth', 1, 'BlockType', 'Inport');
for i = 1:numel(P)
    ph = get_param(P{i}, 'PortHandles');
    ln = get_param(ph.Outport, 'Line');
    if ln == -1, continue; end
    d = get_param(ln, 'DstPortHandle');  d = d(d ~= -1);
    if numel(d) < 2, continue; end
    tag = get_param(P{i}, 'Name');
    delete_line(ln);
    p0 = get_param(P{i}, 'Position');
    add_block('simulink/Signal Routing/Goto', [ss '/Go_in_' tag], 'GotoTag', tag, 'TagVisibility', 'local', ...
              'Position', [p0(3)+40 p0(2) p0(3)+110 p0(4)]);
    pg = get_param([ss '/Go_in_' tag], 'PortHandles');
    add_line(ss, ph.Outport, pg.Inport, 'autorouting', 'on');
    for j = 1:numel(d)
        nb = sprintf('%s/Fr_in_%s_%d', ss, tag, j);
        add_block('simulink/Signal Routing/From', nb, 'GotoTag', tag, 'Position', p0 + [0 25*j 0 25*j]);
        pf = get_param(nb, 'PortHandles');
        add_line(ss, pf.Outport, d(j), 'autorouting', 'on');
    end
end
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
