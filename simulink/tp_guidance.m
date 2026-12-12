function [x_ref, y_ref, xd_ff, yd_ff, psi_ref, pos_mode, tgt_x, tgt_y, goal_x, goal_y, orb_dir, psi_ff] = ...
         tp_guidance(mode, k, bay, x_n, y_n, psi, gate_ok, gate_chi, oa_ok, oa_chi, oa_u, vfh_seen, ...
                     sb_ok, sb_x, sb_y, sb_col, G)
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
%     옆걸음 선회     (2c, 11-30 사용자 설계) G.orbit_style = 1. 카메라가 틸팅이 안 되므로 선수를 늘 부표 중심에
%                    두고(부표가 화면 한가운데) 옆걸음으로 돎. 반경은 앞뒤 속도, 돌기는 옆 속도로 맞춤.
%                    중심은 알려진 좌표에서 시작해 BuoyIn(sb_*) 관측 쪽으로 당김. 끊기면 마지막 추정 그대로.
%                    방향은 본 색으로 (규정 5.2(6) 빨강·초록 시계, 노랑 반시계). 못 봤으면 G.dir.
%                    orb_dir 는 Monitor 가 바퀴 수를 셀 때 씀 (선회 중심은 tgt_x·tgt_y)
%                    G.orbit_style = 0 이면 예전 W08 벡터필드 선회 (비교용)
%#codegen

persistent mode_prev idx crab_x crab_y hold_x hold_y entry_x entry_y via_left idx_c chi_prev
persistent c_x c_y votes dir_cur dir_lock v_ramp h_lead via4 r_int
persistent lat_on lat_x lat_y px_prev py_prev sp_f hold_psi
if isempty(mode_prev)
    mode_prev = -1; idx = 1; crab_x = 0; crab_y = 0; hold_x = 0; hold_y = 0; entry_x = 0; entry_y = 0;
    via_left = false; idx_c = 1; chi_prev = 0;
    lat_on = false; lat_x = 0; lat_y = 0; px_prev = x_n; py_prev = y_n; sp_f = 0; hold_psi = 0;
    c_x = 0; c_y = 0; votes = zeros(1, 3); dir_cur = 1; dir_lock = false; v_ramp = 0; h_lead = 0; via4 = false; r_int = 0;
end
goal_x = x_n;  goal_y = y_n;
entered = (mode ~= mode_prev);
mode_prev = mode;
kk = min(max(round(k), 1), 3);
bb = min(max(round(bay), 1), 3);
% 위치 차분으로 낸 속력 (위치유지 붙잡기용, 1 차 저역 0.5 s)
sp_f = sp_f + (G.Ts/0.5)*(sqrt((x_n - px_prev)^2 + (y_n - py_prev)^2)/G.Ts - sp_f);
px_prev = x_n;  py_prev = y_n;

% 탐색: 부표 중심 추정과 색 투표 (SearchGo 에 들어올 때 알려진 좌표로 초기화)
if round(mode) == 9 && entered
    c_x = G.buoy(kk,1);  c_y = G.buoy(kk,2);  votes = zeros(1, 3);  dir_cur = G.dir(kk);  dir_lock = false;
end
if (round(mode) == 9 || round(mode) == 10) && sb_ok > 0.5
    c_x = c_x + G.a_buoy*(sb_x - c_x);  c_y = c_y + G.a_buoy*(sb_y - c_y);
    cc = min(max(round(sb_col), 1), 3);
    if sb_col > 0.5, votes(cc) = votes(cc) + 1; end
end
if ~dir_lock
    [vm, im] = max(votes);
    if vm >= G.N_col, dir_cur = G.col_dir(im); end
end
orb_dir = dir_cur;

% 기본: 제자리 유지
x_ref = x_n;  y_ref = y_n;  xd_ff = 0;  yd_ff = 0;  psi_ref = psi;  pos_mode = 1;
tgt_x = x_n;  tgt_y = y_n;
psi_ff = 0;     % 선수 제어기에 더할 앞당김 [rad] (탐색 선회만, 12-12)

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
        [x_ref, y_ref, lat_on, lat_x, lat_y] = hold_latch(entered, x_n, y_n, G.wp1(1), G.wp1(2), sp_f, ...
                                                         x_ref, y_ref, lat_on, lat_x, lat_y, G);
        tgt_x = G.wp1(1);  tgt_y = G.wp1(2);
    case 3   % DockSelect: 표식 관측점, 북향
        [x_ref, y_ref, xd_ff, yd_ff, psi_ref, pos_mode] = goto(x_n, y_n, G.look(1), G.look(2), 0, G);
        tgt_x = G.look(1);  tgt_y = G.look(2);
    case 4   % DockApproach: 고른 베이의 옆걸음 시작점, 도착하면 서향
        % 2d (11-30): 베이를 WP1 에서 바로 정하게 되자 WP1 -> 동쪽 베이 직선이 WP1 부표 위를 지나 접촉 1 회.
        %   직선이 부표에서 G.R_clear 안을 지나면 부표 북쪽 경유점(같은 동 좌표, 북 G.via4_n)을 먼저 지나감
        if entered
            via4 = seg_dist(G.wp1_buoy(1), G.wp1_buoy(2), x_n, y_n, G.appr(bb,1), G.appr(bb,2)) < G.R_clear;
            entry_x = G.via4_n;  entry_y = y_n;
        end
        if via4 && sqrt((entry_x - x_n)^2 + (entry_y - y_n)^2) < G.R_goto, via4 = false; end
        if via4
            b = atan2(entry_y - y_n, entry_x - x_n);
            [xd_ff, yd_ff] = vel(min(G.U_tr, 0.6), b);  psi_ref = b;  pos_mode = 0;
        else
            [x_ref, y_ref, xd_ff, yd_ff, psi_ref, pos_mode] = goto(x_n, y_n, G.appr(bb,1), G.appr(bb,2), G.psi_dock, G);
        end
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
        [crab_x, crab_y] = slide(crab_x, crab_y, G.appr(bb,1), G.appr(bb,2), G.V_exit*G.Ts);   % 나올 때는 채점 아님 -> 더 빨리 (11-30)
        x_ref = crab_x;  y_ref = crab_y;  psi_ref = G.psi_dock;  pos_mode = 1;
        tgt_x = G.appr(bb,1);  tgt_y = G.appr(bb,2);
    case 9   % SearchGo(k): 궤도 위 진입점으로 (orbit_entry: 가는 거리와 360° 뒤 더 돌 호를 같이 봄)
        if entered
            via_left = (kk == 1 && y_n > G.via_dock(2));   % 도크 쪽에서 출발하면 경유점부터
            if via_left
                px = G.via_dock(1);  py = G.via_dock(2);
            else
                px = x_n;  py = y_n;
            end
            [entry_x, entry_y] = orbit_entry(px, py, G.buoy(kk,1), G.buoy(kk,2), ...
                                             G.orbit_next(kk,1), G.orbit_next(kk,2), G.dir(kk), G);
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
    case 10  % SearchOrbit(k)
        if entered, chi_prev = psi;  v_ramp = 0;  h_lead = 0;  r_int = 0; end
        dx = x_n - c_x;  dy = y_n - c_y;  r = max(sqrt(dx^2 + dy^2), 1e-3);  th = atan2(dy, dx);
        if G.orbit_style > 0.5
            % 옆걸음 선회: 선수는 부표 중심, 속도는 (반경 방향 보정) + (접선 방향 dir*V)
            if abs(r - G.rd) < 0.3*G.rd, dir_lock = true; end      % 궤도에 붙으면 방향을 굳힘 (도는 중 뒤집히지 않게)
            brg = atan2(-dy, -dx);
            e_h = atan2(sin(brg - psi), cos(brg - psi));
            % 도는 동안 선수 P-D 가 정상상태로 뒤처짐 (오프라인 11-30: 평균 10°) -> 오차를 적분해 지령을 앞당김
            %   부표가 화면 한가운데 오게 하는 것이 이 설계의 핵심이라 남겨 두지 않음
            if abs(e_h) < G.psi_go
                h_lead = min(max(h_lead + G.ki_h*e_h*G.Ts, -G.lead_max), G.lead_max);
            end
            chi = slew(chi_prev, brg + h_lead, G.chi_rate * 0.05);  chi_prev = chi;
            v_ramp = min(v_ramp + G.a_sway*G.Ts, G.V_sway);             % 계단 대신 램프 (1b: 계단 v 지령이면 D6 초과)
            % 부표 방위 오차가 psi_go/2 안이면 전속, psi_go 에서 0 (부표를 아직 못 바라보면 옆으로 안 감)
            Vt = dir_cur * v_ramp * min(1, max(0, 2*(1 - abs(e_h)/G.psi_go)));
            % 빨리 돌면 속도 루프 지연으로 바깥으로 밀림 (11-30 가제보 0.8 m/s: 4.5 -> 5.1 m) -> 반경 오차 적분
            %   궤도에 붙은 뒤(dir_lock)에만 쌓음 (다가오는 동안 쌓이면 넘침)
            if dir_lock, r_int = min(max(r_int + G.ki_rad*(r - G.rd)*G.Ts, -G.U_rad), G.U_rad); end
            Vr = -min(max(G.k_rad*(r - G.rd) + r_int, -G.U_rad), G.U_rad);       % 바깥 + (멀면 안쪽으로)
            % NED 시계방향(theta 증가) 접선 = (-sin th, cos th)
            xd_ff = Vr*cos(th) - Vt*sin(th);
            yd_ff = Vr*sin(th) + Vt*cos(th);
            % 12-12: 앞당김 h_lead 는 지령이 아니라 선수 제어기의 적분 앞먹임으로 넘김 (Control/Heading 이 더함)
            %   동작은 예전(psi_ref = chi)과 같고, psi_ref·D4 플롯은 목표인 부표 방위를 그대로 보여 줌
            psi_ref = atan2(sin(chi - h_lead), cos(chi - h_lead));  psi_ff = h_lead;  pos_mode = 0;
        else
            dir_lock = true;
            chi = loiter(x_n, y_n, c_x, c_y, G.rd, dir_cur*G.pc);
            [xd_ff, yd_ff] = vel(G.U_orbit, chi);  psi_ref = chi;  pos_mode = 0;
        end
        tgt_x = c_x;  tgt_y = c_y;
    case 11  % HoldWP2
        % 11-30: 서향(psi_wp2)으로 돌려 세우면 노랑에서 오는 배가 150° 넘게 제자리에서 돌며 유지 판정이 늦음.
        %   G.wp2_turn = 0 이면 들어온 방향 그대로 멈춤 (Avoid 가 출발하며 돎)
        if entered, hold_psi = atan2(G.wp2(2) - y_n, G.wp2(1) - x_n); end
        if G.wp2_turn > 0.5, hold_psi = G.psi_wp2; end
        [x_ref, y_ref, xd_ff, yd_ff, psi_ref, pos_mode] = goto(x_n, y_n, G.wp2(1), G.wp2(2), hold_psi, G);
        [x_ref, y_ref, lat_on, lat_x, lat_y] = hold_latch(entered, x_n, y_n, G.wp2(1), G.wp2(2), sp_f, ...
                                                         x_ref, y_ref, lat_on, lat_x, lat_y, G);
        tgt_x = G.wp2(1);  tgt_y = G.wp2(2);
    case 12  % Avoid: 1단계는 정해 둔 지그재그 경로를 LOS 로 (2단계에서 VFH 로 바꿈)
        if entered, idx = 1;  idx_c = 1;  chi_prev = psi; end
        U = G.U_avoid;
        if vfh_seen > 0.5
            % 2b: 굵은 경유점 LOS + W09 회피기 (막혔을 때만 회피 침로·속력)
            % 11-30: 굵은 경유점(통로 4 곳)은 목표가 늘 벽 건너 대각선이라 회피기가 76 % 동안 "막힘" 으로 최소 속력.
            %   G.avoid_fine = 1 이면 통로 중심선 경유점(avoid_path)을 목표로 줌 -> 직선이 트여 있으면 LOS 전속,
            %   회피기는 실제로 막혔을 때만 끼어듦
            if G.avoid_fine > 0.5
                [chi, idx_c] = los(x_n, y_n, G.avoid_path, idx_c, G.Delta, G.R_los);
                goal_x = G.avoid_path(idx_c + 1, 1);  goal_y = G.avoid_path(idx_c + 1, 2);
            else
                [chi, idx_c] = los(x_n, y_n, G.avoid_coarse, idx_c, G.Delta, G.R_los);
                goal_x = G.avoid_coarse(idx_c + 1, 1);  goal_y = G.avoid_coarse(idx_c + 1, 2);
            end
            if oa_ok > 0.5
                % 침로는 회피기, 속력은 바닥 G.U_oa_min (11-30: 벽 사이 통로에서 회피기 속력이 최소비 1.5x0.3 에
                %   붙어 0.47 m/s 로 20 m 씩 기어서 Avoid 147 s. 통로 폭 8.1 m 라 직진 구간)
                %   바닥을 늘 깔면 통로 끝 꺾는 자리에서 크게 돌다 서쪽 벽에 닿음 (11-30 시험: 접촉 1, 끼어서 타임아웃)
                %   -> 바닥은 곧게 갈 때만: 회피 침로와 선수 차이가 G.oa_turn 이면 0, 꺾는 경유점 R_oa_slow 안이면 0
                e_c = abs(atan2(sin(oa_chi - psi), cos(oa_chi - psi)));
                d_w = sqrt((goal_x - x_n)^2 + (goal_y - y_n)^2);
                f = max(0, 1 - e_c/G.oa_turn) * min(1, max(0, (d_w - G.R_oa_slow)/2));
                chi = oa_chi;  U = min(G.U_avoid, max(oa_u, G.U_oa_min*f));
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

function [ex, ey] = orbit_entry(px, py, cx, cy, nx, ny, dr, G)
% 선회 진입점 (11-30 시간 단축). 예전에는 배에서 가장 가까운 궤도 점이었는데, 거기서 한 바퀴 돌면
%   다음 목표로 가는 직선이 부표 R_clear 안을 지나는 자리라 더 돌아야 했음 (가제보 노랑 432°, 빨강 367°)
%   가까운 점 둘레 ±60° 후보마다 (가는 거리 / U_tr) + (360° 뒤 더 돌 호 / V_sway) 를 재서 가장 작은 곳
%   dr: 알려진 색 배치로 본 선회 방향 (G.dir). 가는 직선이 부표 R_clear 안을 지나는 후보는 뺌
th0 = atan2(py - cy, px - cx);
best = 1e9;  ex = cx + G.rd*cos(th0);  ey = cy + G.rd*sin(th0);
for j = -6:6
    th = th0 + j*10*pi/180;
    qx = cx + G.rd*cos(th);  qy = cy + G.rd*sin(th);
    if j ~= 0 && seg_dist(cx, cy, px, py, qx, qy) < G.R_clear, continue; end
    % 실제 선회는 진입점 앞뒤 ±20° 어디서든 시작될 수 있음 (도착 판정 R_pt_go 1.5 m 전에 넘어감.
    %   11-30 오프라인: 경계 7° 를 골랐는데 -6° 에서 시작해 다시 464°) -> 셋 중 가장 많이 더 돌 각으로 봄
    ext = 0;
    for sh = -20:20:20
        e = 0;                                 % 더 돌 각 [rad]: 10° 씩 앞으로 가며 나갈 수 있는지 봄
        while e < 2*pi
            a = th + dr*(sh*pi/180 + e);
            ox = G.rd*cos(a);  oy = G.rd*sin(a);   % 부표 중심 기준 배 위치
            vx = nx - (cx + ox);  vy = ny - (cy + oy);  vn = max(sqrt(vx^2 + vy^2), 1e-3);
            if ox*vx + oy*vy >= 0 || abs(ox*vy - oy*vx)/vn >= G.R_exit, break; end
            e = e + 10*pi/180;
        end
        ext = max(ext, e);
    end
    cost = sqrt((qx - px)^2 + (qy - py)^2)/G.U_tr + ext*G.rd/G.V_sway;
    if cost < best, best = cost;  ex = qx;  ey = qy; end
end
end

function [xr, yr, on, lx, ly] = hold_latch(entered, x_n, y_n, tx, ty, sp, xr, yr, on, lx, ly, G)
% 위치유지 붙잡기 (11-30 시간 단축). 1 m/s 로 들어오다 정지점을 0.7 m 지나친 뒤, 정확히 정지점으로 되돌아가며
%   0.1 m/s 안팎으로 6 s 가까이 기어서 정지 판정(V_hold)을 못 셌음 (가제보 HoldWP1 21 s, HoldWP2 40 s)
%   -> 정지점 R_hold 안에서 거의 멈추면(sp < G.V_latch) 그 자리를 정지점으로 삼음. 채점은 부표 5 m 안이라 상관없음
if entered, on = false; end
if ~on && sqrt((x_n - tx)^2 + (y_n - ty)^2) < G.R_hold && sp < G.V_latch
    on = true;  lx = x_n;  ly = y_n;
end
if on, xr = lx;  yr = ly; end
end

function d = seg_dist(px, py, ax, ay, bx, by)
% 점 P 에서 선분 AB 까지 거리
vx = bx - ax;  vy = by - ay;  L2 = vx^2 + vy^2;
if L2 < 1e-9, d = sqrt((px - ax)^2 + (py - ay)^2); return; end
t = min(max(((px - ax)*vx + (py - ay)*vy)/L2, 0), 1);
d = sqrt((px - ax - t*vx)^2 + (py - ay - t*vy)^2);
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
