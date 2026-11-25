function ss = add_motion_model(m, pos)
%ADD_MOTION_MODEL  오프라인 운동모델 (가제보 대신). Navigation 과 같은 태그를 냄
%   입력 포트 1 FL 2 FR 3 FB [N]
%   출력 태그 x_n y_n psi u v r nav_ok x_true y_true
%   출처: 강의 저장소 TP_manual/build_tp_manual.m 의 MotionModel (3 자유도, 선형+제곱 저항)

ss = [m '/MotionModel'];
add_block('built-in/Subsystem', ss, 'Position', pos);
in = {'FL','FR','FB'};
for k = 1:3
    add_block('simulink/Sources/In1', [ss '/' in{k}], 'Port', num2str(k), 'Position', [30 60+(k-1)*60 60 75+(k-1)*60]);
end
add_block('simulink/Sources/Constant', [ss '/p'], 'Value', 'usv_p', 'Position', [30 260 80 280]);
add_block('simulink/User-Defined Functions/MATLAB Function', [ss '/EOM'], 'Position', [160 40 330 300]);
rt = sfroot;
em = rt.find('-isa', 'Stateflow.EMChart', 'Path', [ss '/EOM']);
em.Script = strjoin({
'function xdot = EOM(FL, FR, FB, p, s)'
'%#codegen'
'% 3 자유도 운동방정식 (NED). s = [u v r x_n y_n psi]'''
'u = s(1);  v = s(2);  r = s(3);  psi = s(6);'
'm_s = p(1);  Izz = p(2);  Xu = p(3);  Xuu = p(4);  Yv = p(5);  Yvv = p(6);'
'Nr = p(7);  Nrr = p(8);  b_h = p(9);  l3 = p(10);'
'X = FL + FR;  Y = FB;  N = (FL - FR)*b_h + l3*FB;'
'Dx = (Xu + Xuu*abs(u))*u;  Dy = (Yv + Yvv*abs(v))*v;  Dn = (Nr + Nrr*abs(r))*r;'
'xdot = [(X - Dx)/m_s + v*r; (Y - Dy)/m_s - u*r; (N - Dn)/Izz; ...'
'        u*cos(psi) - v*sin(psi); u*sin(psi) + v*cos(psi); r];'
}, newline);
add_block('simulink/Continuous/Integrator', [ss '/Integ'], 'InitialCondition', 'x0_off', 'Position', [400 150 440 190]);
add_block('simulink/User-Defined Functions/MATLAB Function', [ss '/States'], 'Position', [500 40 640 300]);
em = rt.find('-isa', 'Stateflow.EMChart', 'Path', [ss '/States']);
em.Script = strjoin({
'function [x_n, y_n, psi, u, v, r] = States(s)'
'%#codegen'
'u = s(1);  v = s(2);  r = s(3);  x_n = s(4);  y_n = s(5);'
'psi = atan2(sin(s(6)), cos(s(6)));'
}, newline);
for k = 1:3, add_line(ss, [in{k} '/1'], sprintf('EOM/%d', k), 'autorouting', 'on'); end
add_line(ss, 'p/1', 'EOM/4', 'autorouting', 'on');
add_line(ss, 'EOM/1', 'Integ/1', 'autorouting', 'on');
add_line(ss, 'Integ/1', 'EOM/5', 'autorouting', 'on');
add_line(ss, 'Integ/1', 'States/1', 'autorouting', 'on');
tags = {'x_n','y_n','psi','u','v','r'};
for i = 1:6
    y = 40 + (i-1)*60;
    add_block('simulink/Signal Routing/Goto', [ss '/Go_' tags{i}], 'GotoTag', tags{i}, ...
              'TagVisibility', 'global', 'Position', [720 y 800 y+25]);
    add_line(ss, sprintf('States/%d', i), ['Go_' tags{i} '/1'], 'autorouting', 'on');
end
% 참값 = 상태 그대로, nav_ok = 1
extra = {'x_true', 'States/1'; 'y_true', 'States/2'};
for i = 1:2
    y = 420 + (i-1)*50;
    add_block('simulink/Signal Routing/Goto', [ss '/Go_' extra{i,1}], 'GotoTag', extra{i,1}, ...
              'TagVisibility', 'global', 'Position', [720 y 800 y+25]);
    add_line(ss, extra{i,2}, ['Go_' extra{i,1} '/1'], 'autorouting', 'on');
end
add_block('simulink/Sources/Constant', [ss '/One'], 'Value', '1', 'Position', [600 520 640 540]);
add_block('simulink/Signal Routing/Goto', [ss '/Go_nav_ok'], 'GotoTag', 'nav_ok', ...
          'TagVisibility', 'global', 'Position', [720 520 800 545]);
add_line(ss, 'One/1', 'Go_nav_ok/1', 'autorouting', 'on');
end
