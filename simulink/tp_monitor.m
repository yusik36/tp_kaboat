function [gate_cnt, at_pt, hold_ok, align_ok, bay_id, bay_conf, orbit_deg, fin_cross] = ...
         tp_monitor(mode, k, x_n, y_n, psi, u, v, psi_ref, tgt_x, tgt_y, orb_dir, dk_bay, dk_conf, G)
%TP_MONITOR  MissionFSM 에 넣을 판정 플래그 (MissionMonitor 블록이 부름). 좌표는 NED
%
%   gate_cnt   게이트선(북 좌표)을 순서대로 넘은 수. GateRun 동안만 셈
%   at_pt      지금 목표점(Guidance 의 tgt)까지 R_pt 안 (이동 mode 는 R_pt_go)
%   hold_ok    목표점 R_hold 안 + 속력 V_hold 이하가 T_hold 동안 이어짐 (위치유지·베이 안 정지)
%   align_ok   자세오차 psi_tol 안 + |u| < U_align (도킹 정렬)
%   bay_id     지정 표식과 맞는 베이 (2d: DockIn 의 dk_bay, HoldWP1 부터 표를 쌓음)
%              표식을 못 본 채 관측점에서 G.T_bay_fb 를 넘기면 G.bay_fixed 로 내려감 (오프라인판도 이 길)
%   bay_conf   그 베이의 표 수 (DockIn dk_conf). FSM 은 N_conf 이상이면 결정
%   orbit_deg  부표 둘레를 규정 방향으로 돈 누적 각 [deg]. 궤도 근처에 오면 세기 시작 (W08 TurnCount)
%              중심은 Guidance 의 tgt (인지로 고친 부표 중심), 방향은 orb_dir (본 색으로 정한 방향, 2c)
%   fin_cross  종료선(동 -70) 을 넘음
%#codegen

persistent mode_prev k_prev cnt t_hold conf armed th_prev acc t_fb
if isempty(mode_prev)
    mode_prev = -1; k_prev = -1; cnt = 0; t_hold = 0; conf = 0; armed = 0; th_prev = 0; acc = 0; t_fb = 0;
end
m = round(mode);  kk = min(max(round(k), 1), 3);
if m ~= mode_prev || kk ~= k_prev
    t_hold = 0;  conf = 0;  armed = 0;  acc = 0;
    if m == 1 && mode_prev ~= 1, cnt = 0; end
end
mode_prev = m;  k_prev = kk;

% 게이트: 다음 게이트선을 넘을 때마다 하나씩
if m == 1 && cnt < numel(G.gate_xn)
    if x_n > G.gate_xn(cnt + 1), cnt = cnt + 1; end
end
gate_cnt = cnt;

d = sqrt((tgt_x - x_n)^2 + (tgt_y - y_n)^2);
if m == 9 || m == 4 || m == 3
    at_pt = double(d < G.R_pt_go);
else
    at_pt = double(d < G.R_pt);
end

spd = sqrt(u^2 + v^2);
if (m == 2 || m == 7 || m == 11) && d < G.R_hold && spd < G.V_hold
    t_hold = t_hold + G.Ts;
else
    t_hold = 0;
end
hold_ok = double(t_hold >= G.T_hold);

e = psi_ref - psi;  e = atan2(sin(e), cos(e));
align_ok = double(m == 5 && abs(e) < G.psi_tol && abs(u) < G.U_align);

bay_id = 0;  bay_conf = 0;
if m == 3
    if dk_bay > 0.5
        bay_id = dk_bay;  bay_conf = dk_conf;
    end
    if d < G.R_pt_go, t_fb = t_fb + G.Ts; else, t_fb = 0; end
    if bay_conf < G.N_bay && t_fb > G.T_bay_fb       % 관측점에서 오래 못 보면 고정 베이 (fail 은 아님, 기록으로 확인)
        bay_id = G.bay_fixed;  bay_conf = G.N_bay;
    end
else
    t_fb = 0;
end
conf = bay_conf;

% 선회 각: 궤도 반경 근처(0.3 rd)에 들어온 뒤부터, 규정 방향(시계 +)으로 돈 각만 더함
if m == 10
    dx = x_n - tgt_x;  dy = y_n - tgt_y;
    r = sqrt(dx^2 + dy^2);  th = atan2(dy, dx);
    if armed < 0.5
        if abs(r - G.rd) <= 0.3*G.rd, armed = 1; th_prev = th; end
    else
        dth = th - th_prev;  dth = atan2(sin(dth), cos(dth));
        acc = acc + orb_dir*dth;         % NED 에서 theta 증가 = 시계방향
        th_prev = th;
    end
end
orbit_deg = acc*180/pi;
% 360° 를 넘겨도 다음 목표로 가는 직선이 부표에서 G.R_exit 안을 지나면 조금 더 돎
%   예전(11-30 까지)은 "원 밖으로 나가며 출발"(내적 > 0)만 허용해 빨강 419°, 노랑 481° 까지 돎
%   직선이 부표를 R_exit 밖으로 비켜 가기만 하면 되므로 그만큼 일찍 나감 (시간 단축 11-30)
if m == 10 && orbit_deg >= 360
    dx = x_n - tgt_x;  dy = y_n - tgt_y;
    nx = G.orbit_next(kk,1) - x_n;  ny = G.orbit_next(kk,2) - y_n;
    if dx*nx + dy*ny < 0
        dn = max(sqrt(nx^2 + ny^2), 1e-3);
        if abs(dx*ny - dy*nx)/dn < G.R_exit        % 부표 중심에서 직선까지 거리
            orbit_deg = 359.9;
        end
    end
end

fin_cross = double(y_n < G.fin_yn);
end
