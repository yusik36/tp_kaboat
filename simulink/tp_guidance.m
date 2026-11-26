function [x_ref, y_ref, xd_ff, yd_ff, psi_ref, pos_mode, tgt_x, tgt_y, goal_x, goal_y] = ...
         tp_guidance(mode, k, bay, x_n, y_n, psi, gate_ok, gate_chi, oa_ok, oa_chi, oa_u, vfh_seen, G)
%TP_GUIDANCE  mode 별 지령 생성 (Guidance 블록이 부름). 좌표는 전부 NED
%
%   출력은 Control 입력과 같음: 위치 지령, 속도 지령, 선수각 지령, pos_mode
%   tgt_x tgt_y 는 지금 mode 의 목표점 (Monitor 가 도착·위치유지 판정에 씀)
%
%   가져온 것 (강의 저장소)
%     LOS            W08 Guidance/WpManager (경로점 장부 + LOS 선수각)
%     벡터필드 선회   W08 Guidance/LoiterVF  (Jung 외 식 30)
%     접안 단계       W08 Guidance/BerthRef  (접근 → 자세 맞춤 → 순수 옆걸음 → 정지)
%   새로 넣은 것
%     goto           정지점 앞에서 감속하는 이동 (1b 시험: 0.8 m/s 에서 위치 mode 로 바꾸면 1.6 m 지나침)
%     옆걸음 램프     기준점을 V_crab 로 미끄러뜨림 (1b 시험: 계단 v 지령이면 D6 RMS 0.170 > 0.15)
%     게이트 인지     gate_ok·gate_chi (GateIn <- /tp/gate). GateRun 에서 인지 통로를 따라가고 끊기면 LOS
%     장애물 회피     oa_ok·oa_chi·oa_u (AvoidIn <- W09 /vfh/command). 회피기가 붙었으면(vfh_seen) 굵은 경유점
%                    LOS 를 기본으로 하고 oa 일 때만 회피 침로. goal_x·goal_y 는 지금 쫓는 경유점 (회피기에 보냄)
%     경계 보호       Avoid 중 가상경계선(북 -46·-8)까지 fence_guard 안이면 바깥쪽 침로 성분을 막음 (이탈 = 실격)
%     침로 변화율     GateRun·Avoid 에서 psi_ref 변화를 chi_rate 로 제한 (인지·회피↔LOS 전환 때 계단 방지)
%#codegen

persistent mode_prev idx crab_x crab_y hold_x hold_y entry_x entry_y via_left idx_c chi_prev
if isempty(mode_prev)
    mode_prev = -1; idx = 1; crab_x = 0; crab_y = 0; hold_x = 0; hold_y = 0; entry_x = 0; entry_y = 0;
    via_left = false; idx_c = 1; chi_prev = 0;
end
goal_x = x_n;  goal_y = y_n;
entered = (mode ~= mode_prev);
mode_prev = mode;
kk = min(max(round(k), 1), 3);
bb = min(max(round(bay), 1), 3);

% 기본: 제자리 유지
x_ref = x_n;  y_ref = y_n;  xd_ff = 0;  yd_ff = 0;  psi_ref = psi;  pos_mode = 1;
tgt_x = x_n;  tgt_y = y_n;

switch round(mode)
    case 1   % GateRun: 게이트 중심 경로를 LOS 로
        if entered, idx = 1; end
        [chi, idx] = los(x_n, y_n, G.gate_path, idx, G.Delta, G.R_los);   % 경로점 장부는 늘 갱신해 둠
        if G.use_gate_percep > 0.5 && gate_ok > 0.5
            chi = gate_chi;     % 인지 통로의 목표점 방향 (GateIn). 끊기면 아래 LOS 로 내려감 (피지카 Stage-6 의 맨 아래 안전망)
        end
        if entered, chi_prev = psi; end
        chi = slew(chi_prev, chi, G.chi_rate * 0.05);  chi_prev = chi;
        [xd_ff, yd_ff] = vel(G.U_gate, chi);  psi_ref = chi;  pos_mode = 0;
        tgt_x = G.gate_path(end, 1);  tgt_y = G.gate_path(end, 2);
    case 2   % HoldWP1
        [x_ref, y_ref, xd_ff, yd_ff, psi_ref, pos_mode] = goto(x_n, y_n, G.wp1(1), G.wp1(2), G.psi_wp1, G);
        tgt_x = G.wp1(1);  tgt_y = G.wp1(2);
    case 3   % DockSelect: 표식 관측점, 북향
        [x_ref, y_ref, xd_ff, yd_ff, psi_ref, pos_mode] = goto(x_n, y_n, G.look(1), G.look(2), 0, G);
        tgt_x = G.look(1);  tgt_y = G.look(2);
    case 4   % DockApproach: 고른 베이의 옆걸음 시작점, 도착하면 서향
        [x_ref, y_ref, xd_ff, yd_ff, psi_ref, pos_mode] = goto(x_n, y_n, G.appr(bb,1), G.appr(bb,2), G.psi_dock, G);
        tgt_x = G.appr(bb,1);  tgt_y = G.appr(bb,2);
    case 5   % DockAlign: 시작점에 묶고 서향으로 맞추며 멈춤
        x_ref = G.appr(bb,1);  y_ref = G.appr(bb,2);  psi_ref = G.psi_dock;  pos_mode = 1;
        tgt_x = x_ref;  tgt_y = y_ref;
    case 6   % DockCrab: 기준점을 베이 안쪽으로 미끄러뜨림. 선수각은 그대로
        if entered, crab_x = G.appr(bb,1);  crab_y = G.appr(bb,2); end
        [crab_x, crab_y] = slide(crab_x, crab_y, G.inbay(bb,1), G.inbay(bb,2), G.V_crab*G.Ts);
        x_ref = crab_x;  y_ref = crab_y;  psi_ref = G.psi_dock;  pos_mode = 1;
        tgt_x = G.inbay(bb,1);  tgt_y = G.inbay(bb,2);
    case 7   % DockHold
        x_ref = G.inbay(bb,1);  y_ref = G.inbay(bb,2);  psi_ref = G.psi_dock;  pos_mode = 1;
        tgt_x = x_ref;  tgt_y = y_ref;
    case 8   % DockExit: 옆걸음으로 시작점까지 되돌아 나옴
        if entered, crab_x = G.inbay(bb,1);  crab_y = G.inbay(bb,2); end
        [crab_x, crab_y] = slide(crab_x, crab_y, G.appr(bb,1), G.appr(bb,2), G.V_crab*G.Ts);
        x_ref = crab_x;  y_ref = crab_y;  psi_ref = G.psi_dock;  pos_mode = 1;
        tgt_x = G.appr(bb,1);  tgt_y = G.appr(bb,2);
    case 9   % SearchGo(k): 궤도 위에서 배와 가장 가까운 점으로
        if entered
            via_left = (kk == 1 && y_n > G.via_dock(2));   % 도크 쪽에서 출발하면 경유점부터
            if via_left
                px = G.via_dock(1);  py = G.via_dock(2);
            else
                px = x_n;  py = y_n;
            end
            dx = px - G.buoy(kk,1);  dy = py - G.buoy(kk,2);  d = max(sqrt(dx^2 + dy^2), 1e-3);
            entry_x = G.buoy(kk,1) + G.rd*dx/d;  entry_y = G.buoy(kk,2) + G.rd*dy/d;
        end
        if via_left && sqrt((G.via_dock(1) - x_n)^2 + (G.via_dock(2) - y_n)^2) < G.R_goto
            via_left = false;
        end
        if via_left
            b = atan2(G.via_dock(2) - y_n, G.via_dock(1) - x_n);
            [xd_ff, yd_ff] = vel(G.U_tr, b);  psi_ref = b;  pos_mode = 0;   % 경유점은 멈추지 않고 지나감
        else
            b = atan2(entry_y - y_n, entry_x - x_n);
            [x_ref, y_ref, xd_ff, yd_ff, psi_ref, pos_mode] = goto(x_n, y_n, entry_x, entry_y, b, G);
            if pos_mode > 0.5, psi_ref = psi; end      % 도착하면 선수각을 그대로 둠 (불필요한 회전 없이 선회로)
        end
        tgt_x = entry_x;  tgt_y = entry_y;
    case 10  % SearchOrbit(k): 벡터필드 선회. 방향 부호는 색으로
        chi = loiter(x_n, y_n, G.buoy(kk,1), G.buoy(kk,2), G.rd, G.dir(kk)*G.pc);
        [xd_ff, yd_ff] = vel(G.U_orbit, chi);  psi_ref = chi;  pos_mode = 0;
        tgt_x = G.buoy(kk,1);  tgt_y = G.buoy(kk,2);
    case 11  % HoldWP2
        [x_ref, y_ref, xd_ff, yd_ff, psi_ref, pos_mode] = goto(x_n, y_n, G.wp2(1), G.wp2(2), G.psi_wp2, G);
        tgt_x = G.wp2(1);  tgt_y = G.wp2(2);
    case 12  % Avoid: 1단계는 정해 둔 지그재그 경로를 LOS 로 (2단계에서 VFH 로 바꿈)
        if entered, idx = 1;  idx_c = 1;  chi_prev = psi; end
        U = G.U_avoid;
        if vfh_seen > 0.5
            % 2b: 굵은 경유점 LOS + W09 회피기 (막혔을 때만 회피 침로·속력)
            [chi, idx_c] = los(x_n, y_n, G.avoid_coarse, idx_c, G.Delta, G.R_los);
            goal_x = G.avoid_coarse(idx_c + 1, 1);  goal_y = G.avoid_coarse(idx_c + 1, 2);
            if oa_ok > 0.5
                chi = oa_chi;  U = min(G.U_avoid, max(oa_u, 0.3));
            end
        else
            % 회피기가 없으면 (오프라인판) 1단계 지그재그 경로
            [chi, idx] = los(x_n, y_n, G.avoid_path, idx, G.Delta, G.R_los);
            goal_x = G.avoid_path(idx + 1, 1);  goal_y = G.avoid_path(idx + 1, 2);
        end
        chi = fence(chi, x_n, y_n, G);
        chi = slew(chi_prev, chi, G.chi_rate * 0.05);  chi_prev = chi;
        [xd_ff, yd_ff] = vel(U, chi);  psi_ref = chi;  pos_mode = 0;
        tgt_x = G.avoid_path(end, 1);  tgt_y = G.avoid_path(end, 2);
    case 13  % Finish: 들어온 자리에서 멈춤
        if entered, hold_x = x_n;  hold_y = y_n; end
        x_ref = hold_x;  y_ref = hold_y;  psi_ref = G.psi_dock;  pos_mode = 1;
        tgt_x = hold_x;  tgt_y = hold_y;
end
end

% ------------------------------------------------------------------------------
function [chi, idx] = los(x_n, y_n, P, idx_prev, Delta, R)
% W08 WpManager 의 LOS. 구간 P(k) -> P(k+1), 다음 점 R 안이면 다음 구간으로
n = size(P, 1);
kk = min(max(idx_prev, 1), n-1);
d_next = sqrt((P(kk+1,1) - x_n)^2 + (P(kk+1,2) - y_n)^2);
if d_next <= R && kk < n-1, kk = kk + 1; end
xk = P(kk,1);  yk = P(kk,2);  xk1 = P(kk+1,1);  yk1 = P(kk+1,2);
pi_p = atan2(yk1 - yk, xk1 - xk);
y_e  = -(x_n - xk)*sin(pi_p) + (y_n - yk)*cos(pi_p);
chi  = pi_p - atan(y_e / Delta);
idx  = kk;
end

function chi = loiter(x_n, y_n, x_c, y_c, rd, pc)
% W08 LoiterVF (Jung 외 식 30). pc > 0 시계, pc < 0 반시계
dx = x_n - x_c;  dy = y_n - y_c;
r = max(sqrt(dx^2 + dy^2), 1e-6);
theta = atan2(dy, dx);
c = theta + atan2(pc*r, -(r - rd));
chi = atan2(sin(c), cos(c));
end

function [x_ref, y_ref, xd, yd, psi_ref, pos_mode] = goto(x_n, y_n, tx, ty, psi_end, G)
% 멀면 목표를 바라보고 감속하며 이동 (속도 mode), R_goto 안이면 위치 mode 로 정지·유지
dx = tx - x_n;  dy = ty - y_n;  d = sqrt(dx^2 + dy^2);
x_ref = tx;  y_ref = ty;
if d > G.R_goto
    U = min(G.U_tr, G.slow*d);
    b = atan2(dy, dx);
    xd = U*cos(b);  yd = U*sin(b);  psi_ref = b;  pos_mode = 0;
else
    xd = 0;  yd = 0;  psi_ref = psi_end;  pos_mode = 1;
end
end

function [x, y] = slide(x, y, tx, ty, step)
% 기준점을 목표 쪽으로 한 스텝에 step 만큼 옮김
dx = tx - x;  dy = ty - y;  d = sqrt(dx^2 + dy^2);
if d <= step
    x = tx;  y = ty;
else
    x = x + step*dx/d;  y = y + step*dy/d;
end
end

function [xd, yd] = vel(U, chi)
xd = U*cos(chi);  yd = U*sin(chi);
end

function c = slew(c_prev, c_cmd, step)
% 침로 기준값을 한 스텝에 step [rad] 까지만 돌림 (각도 감기 처리)
d = atan2(sin(c_cmd - c_prev), cos(c_cmd - c_prev));
d = min(max(d, -step), step);
c = atan2(sin(c_prev + d), cos(c_prev + d));
end

function chi = fence(chi, x_n, y_n, G)
% 가상경계선(북 G.fence_n, 동 G.fence_e 구간) 가까이에서 바깥으로 향하는 북·남 성분을 지움 (NED: x 북, y 동)
% 이탈은 실격이라 회피기 판단보다 우선. 경계 밖 동·서 끝은 진입·종료구라 걸지 않음
if y_n < G.fence_e(1) || y_n > G.fence_e(2), return; end
vn = cos(chi);  ve = sin(chi);
if (x_n > G.fence_n(2) - G.fence_guard && vn > 0) || (x_n < G.fence_n(1) + G.fence_guard && vn < 0)
    vn = 0;
    if abs(ve) < 1e-3, ve = -1; end      % 정북·정남이었으면 서쪽(진행 방향)으로
    chi = atan2(vn, ve);
end
end
