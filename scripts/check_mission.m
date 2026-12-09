function R = check_mission(log_tp, ttl)
%CHECK_MISSION  전 구간 주행 기록을 평가하고 코스 지도 위에 궤적을 그림
%   R = check_mission(out.log_tp, '제목')
%   보는 것
%     - seg 순서가 0 -> 7 인가, 구간별 시각, fail 비트
%     - 가상경계선 이탈 (실격), 선체와 장애물 최소 이격 (선체 사각형 둘레 점으로 근사)
%     - 위치유지 구간 RMS (D7), 옆걸음 구간 자세오차·|u|·|v| (B3), 총 시간 (B4)
%   장애물 좌표는 TP_haeyang/make_haeyang_world.py 에서 옮김. 크기는 근사값

if nargin < 2, ttl = ''; end
t = log_tp.Time;  D = squeeze(log_tp.Data);
if size(D, 1) ~= numel(t), D = D.'; end
ok = D(:, 27) > 0.5;  t = t(ok);  D = D(ok, :);
seg = D(:,1);  mode = D(:,2);  fail = D(:,5);
xn = D(:,6);  yn = D(:,7);  psi = D(:,8);  u = D(:,9);  v = D(:,10);
xr = D(:,12);  yr = D(:,13);  pr = D(:,14);  vc = D(:,16);
xe = yn;  ye = xn;                                     % ENU 로 (그림·장애물 좌표가 ENU)
ssa = @(a) atan2(sin(a), cos(a));

segname = {'Init','GateRun','HoldWP1','Dock','Search','HoldWP2','Avoid','Finish'};
fprintf('\n=== 전 구간 주행 %s ===\n', ttl);
chg = [1; find(diff(seg) ~= 0) + 1];
for i = 1:numel(chg)
    s = seg(chg(i));
    if i < numel(chg), te = t(chg(i+1)); else, te = t(end); end
    fprintf('  seg %d %-8s %6.1f ~ %6.1f s (%5.1f s)\n', s, segname{s+1}, t(chg(i)), te, te - t(chg(i)));
end
fin = find(seg == 7, 1);
R.t_finish = NaN;  if ~isempty(fin), R.t_finish = t(fin); end
R.fail = fail(end);
R.seg_order_ok = all(diff(seg) >= 0) && seg(end) == 7;
fprintf('  seg 순서 0->7: %s,  fail = %d,  종료 시각 %.1f s (7분 30초 = 450 s)\n', ...
        tf(R.seg_order_ok), R.fail, R.t_finish);
if size(D, 2) >= 30
    R.contacts = max(D(:, 30));
    fprintf('  접촉 회차 (가제보 /vrx/contacts): %d\n', R.contacts);
    ci = find(diff([0; D(:, 30)]) > 0);
    for i = ci.', fprintf('     %d 회째: t = %.1f s, seg %d mode %d, 동 %.1f 북 %.1f\n', D(i,30), t(i), seg(i), mode(i), yn(i), xn(i)); end
end

% 게이트 인지 (31 gate_ok 32 gate_npass 33 gate_state). GateRun(seg 1) 동안만
if size(D, 2) >= 33
    g1 = seg == 1;
    R.gate_ok_frac = mean(D(g1, 31));
    % 노드는 GateRun 뒤에도 진입·종료 게이트를 계속 세므로 GateRun 구간만. 단 GateRun 은 알려진 게이트선으로
    % 끝나고 인지 카운트는 0.1~0.2 m 늦게 올라가서 끝나고 2 s 뒤까지 봄
    ie = min(find(g1, 1, 'last') + 40, numel(t));
    R.gate_npass = max(D(1:ie, 32));
    st = D(g1, 33);
    fprintf('  게이트 인지: GateRun 중 인지 침로 사용 %.0f %%, 인지 통과 수 %d (게이트선 기준 %d), 상태 OK %.0f %% ONE_SIDE %.0f %% BLOCKED %.0f %% LOST %.0f %%\n', ...
            100*R.gate_ok_frac, R.gate_npass, max(D(:, 20)), 100*mean(st == 1), 100*mean(st == 2), ...
            100*mean(st == 3), 100*mean(st == 0));
end

% mode 순서
mc = mode([true; diff(mode) ~= 0]).';
fprintf('  mode 순서: %s\n', mat2str(mc));

% 가상경계선: 장애물 구간(seg 6) 동안 선체 중심이 경계 안인가
in6 = seg == 6;
fence = [-70 -30 -46 -8];
outside = in6 & (ye < fence(3) | ye > fence(4)) & xe > fence(1) & xe < fence(2);
R.fence_out = any(outside);
fprintf('  가상경계선 이탈(선체 중심): %s\n', tf(~R.fence_out, '없음', '있음 (실격)'));

% 선체와 장애물 최소 이격
[circ, segs] = obstacles();
L = 4.9;  B = 2.46;
hull = [linspace(-L/2, L/2, 9)', -B/2*ones(9,1); linspace(-L/2, L/2, 9)', B/2*ones(9,1); ...
        L/2*ones(5,1), linspace(-B/2, B/2, 5)'; -L/2*ones(5,1), linspace(-B/2, B/2, 5)'];   % 선체 좌표 [앞, 우현]
dmin = inf(numel(t), 1);
for i = 1:5:numel(t)
    c = cos(psi(i));  s = sin(psi(i));
    % 선체 [앞 f, 우현 r] -> NED -> ENU
    pn = xn(i) + hull(:,1)*c - hull(:,2)*s;
    pe = yn(i) + hull(:,1)*s + hull(:,2)*c;
    d = inf;
    for j = 1:size(circ, 1)
        d = min(d, min(hypot(pe - circ(j,1), pn - circ(j,2))) - circ(j,3));
    end
    for j = 1:size(segs, 1)
        d = min(d, min(pt_seg(pe, pn, segs(j,1:4))) - segs(j,5));
    end
    dmin(i) = d;
end
[R.dmin, im] = min(dmin);
fprintf('  선체-장애물 최소 이격 %.2f m (t = %.1f s, seg %d, 동 %.1f 북 %.1f)\n', R.dmin, t(im), seg(im), xe(im), ye(im));
for s = 1:6
    q = seg == s & isfinite(dmin);
    if any(q), fprintf('     seg %d %-8s 최소 %.2f m\n', s, segname{s+1}, min(dmin(q))); end
end

% 위치유지 RMS (마지막 hold 구간 hold_ok 전 6 s)
for s = [2 5]
    q = seg == s & mode ~= 0;
    if any(q)
        tq = t(q);  w = q & t >= tq(end) - 6;
        e = hypot(xr(w) - xn(w), yr(w) - yn(w));
        fprintf('  seg %d 위치유지 마지막 6 s 위치 RMS %.3f m (D7 1.0)\n', s, sqrt(mean(e.^2)));
        if size(D, 2) >= 44                       % 가산 F4 residual 개입 (12-09 부터 기록)
            a = D(q, 42) > 0.5;
            fprintf('     F4 residual 개입 %.1f s (구간의 %.0f %%), 보정력 평균 %.1f N, 최대 %.1f N\n', ...
                    sum(a)*median(diff(t)), 100*mean(a), mean(hypot(D(q & D(:,42) > 0.5, 43), D(q & D(:,42) > 0.5, 44))), ...
                    max([0; hypot(D(q, 43), D(q, 44))]));
        end
    end
end
% 옆걸음 품질 (mode 6 DockCrab)
q = mode == 6;
if any(q)
    epsi = abs(rad2deg(ssa(pr(q) - psi(q))));
    dtv = sum(abs(v(q)) > 0.3) * median(diff(t));
    R.crab = [max(epsi), max(abs(u(q))), dtv, sqrt(mean((vc(q) - v(q)).^2))];
    fprintf('  옆걸음: 최대 자세오차 %.2f° (5), 최대 |u| %.3f (0.25), |v|>0.3 지속 %.1f s (2), v RMS %.3f (D6 0.15)\n', R.crab);
end

% 그림
figure('Name', ['check_mission ' ttl], 'Position', [60 60 1000 800]);
hold on; axis equal; grid on;
th = linspace(0, 2*pi, 30);
for j = 1:size(circ, 1)
    fill(circ(j,1) + circ(j,3)*cos(th), circ(j,2) + circ(j,3)*sin(th), [0.6 0.6 0.6], 'EdgeColor', 'none');
end
for j = 1:size(segs, 1)
    plot(segs(j,[1 3]), segs(j,[2 4]), 'Color', [0.5 0.5 0.5], 'LineWidth', 3);
end
plot(fence([1 2 2 1 1]), fence([3 3 4 4 3]), 'r:');
cm = lines(8);
for s = 0:7
    q = seg == s;
    if any(q), plot(xe(q), ye(q), '-', 'Color', cm(s+1,:), 'LineWidth', 1.5, 'DisplayName', segname{s+1}); end
end
plot(xe(im), ye(im), 'kx', 'MarkerSize', 12, 'LineWidth', 2);
xlabel('동 [m]'); ylabel('북 [m]'); title(['전 구간 궤적 ' ttl]);
xlim([-80 15]); ylim([-50 35]);
end

function [circ, segs] = obstacles()
% circ: [동 북 반지름],  segs: [동1 북1 동2 북2 반폭]  (ENU)
gy = [-26 -20.5 -15 -9.5 -4 1.5];  gx = [0 2.6 2.6 0 -2.6 -2.6];
circ = [gx'+4.5 gy' 0.75*ones(6,1); gx'-4.5 gy' 0.75*ones(6,1)];      % 항로 게이트 부표
circ = [circ; 0 10 0.5; -20 -14 0.5];                                    % 위치유지 부표
circ = [circ; -31 28 0.75; -57 23 0.75; -42 7 0.75];                     % 탐색 부표
circ = [circ; -30 -10 0.75; -30 -20 0.75; -70 -34 0.75; -70 -44 0.75];   % 진입·종료 게이트
dome = [-34 -11; -44 -43; -54 -11; -64 -43; -31.8 -26; -31.8 -40; -49 -44.8; -59 -10.2; -67.5 -14];
circ = [circ; dome 0.9*ones(9,1)];
circ = [circ; -39 -8.6 0.6; -59 -45.4 0.6; -67 -8.6 0.6];               % 기둥
bar = [-34 -33.5; -44 -20.5; -54 -33.5; -64 -20.5];                     % 차단벽 중심, 길이 22, 남북 방향
segs = [bar(:,1) bar(:,2)-11 bar(:,1) bar(:,2)+11 0.45*ones(4,1)];
% 도크 (근사): 베이 사이 벽 x = ±4.3, 바깥 벽 ±13.2+-0.3, 뒷벽 북 29.5
for x = [-12.9 -4.3 4.3 12.9]
    segs = [segs; x 22.5 x 29.8 0.3]; %#ok<AGROW>
end
segs = [segs; -13.2 29.5 13.2 29.5 0.3];
end

function d = pt_seg(px, py, s)
ax = s(1); ay = s(2); bx = s(3); by = s(4);
vx = bx - ax;  vy = by - ay;
tt = ((px - ax)*vx + (py - ay)*vy) / (vx^2 + vy^2);
tt = min(max(tt, 0), 1);
d = hypot(px - (ax + tt*vx), py - (ay + tt*vy));
end

function s = tf(c, a, b)
if nargin < 2, a = '예'; b = '아니오'; end
if c, s = a; else, s = b; end
end
