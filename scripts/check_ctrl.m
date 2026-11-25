function R = check_ctrl(log_ctrl)
%CHECK_CTRL  tp_ctrl_test 기록으로 Control 을 평가
%   단계마다 마지막 10 s 를 정상상태로 보고 잼 (단계 전환 직후 과도는 뺌)
%   미리 보는 채점 기준: 위치유지 RMS <= 1.0 m (D7), 헤딩 RMS <= 5 deg (D4),
%                        u RMS <= 0.2 m/s (D5), 옆걸음 v RMS <= 0.15 m/s (D6)

t = log_ctrl.Time;  D = squeeze(log_ctrl.Data);
if size(D, 1) ~= numel(t), D = D.'; end
ok = D(:, 17) > 0.5;  t = t(ok);  D = D(ok, :);
ph = D(:,1);  xn = D(:,2);  yn = D(:,3);  psi = D(:,4);  u = D(:,5);  v = D(:,6);
xr = D(:,8);  yr = D(:,9);  pr = D(:,10);  uc = D(:,11);  vc = D(:,12);
F = D(:, 13:15);
rms_ = @(e) sqrt(mean(e.^2));
ssa = @(a) atan2(sin(a), cos(a));
name = {'P1 유지(0,-32)', 'P2 후진', 'P3 옆걸음', 'P4 90도 회전', 'P5 속도추종 남', 'P6 유지(-4,-50)'};

fprintf('\n=== Control 검증 ===\n');
fprintf('%-16s %10s %10s %10s %12s %8s\n', '단계', '위치RMS[m]', '끝오차[m]', '헤딩RMS[°]', '속도RMS[m/s]', '포화[%]');
R = struct();
for p = 1:6
    in = ph == p;  tp = t(in);
    ss = in & t >= max(tp) - 10;               % 마지막 10 s
    epos = hypot(xr(ss) - xn(ss), yr(ss) - yn(ss));
    epsi = rad2deg(ssa(pr(ss) - psi(ss)));
    sat = 100 * mean(any(abs(F(in, 1:2)) >= 499, 2) | abs(F(in, 3)) >= 249);
    if p == 5
        mv = in & t >= min(tp) + 8;            % 선회 과도 8 s 뺌
        ev = rms_(uc(mv) - u(mv));  epos_rms = NaN;  eend = NaN;
    elseif p == 3
        mv = in & abs(vc) > 0.05;              % 옆으로 움직이는 동안
        ev = rms_(vc(mv) - v(mv));  epos_rms = rms_(epos);  eend = epos(end);
    else
        ev = NaN;  epos_rms = rms_(epos);  eend = epos(end);
    end
    fprintf('%-16s %10.3f %10.3f %10.2f %12.3f %8.1f\n', name{p}, epos_rms, eend, rms_(epsi), ev, sat);
    R.(sprintf('P%d', p)) = struct('pos_rms', epos_rms, 'end_err', eend, 'psi_rms', rms_(epsi), 'vel_rms', ev, 'sat', sat);
end
in3 = ph == 3;
fprintf('P3 옆걸음 동안 최대 자세오차 %.2f°, 최대 |u| %.3f m/s, 최대 |v| %.3f m/s  (B3 문턱 5°, 0.25)\n', ...
        max(abs(rad2deg(ssa(pr(in3) - psi(in3))))), max(abs(u(in3))), max(abs(v(in3))));

figure('Name', 'check_ctrl', 'Position', [100 100 900 700]);
subplot(2,2,[1 3]); plot(yn, xn, 'b'); hold on; plot(yr, xr, 'r.', 'MarkerSize', 4);
axis equal; grid on; xlabel('동 y_n [m]'); ylabel('북 x_n [m]'); legend('실제', '지령', 'Location', 'best'); title('궤적');
subplot(2,2,2); plot(t, rad2deg(psi), t, rad2deg(pr), '--'); grid on; ylabel('\psi [deg]'); title('헤딩');
subplot(2,2,4); plot(t, u, t, uc, '--', t, v, t, vc, '--'); grid on; ylabel('[m/s]'); xlabel('t [s]');
legend('u', 'u_{cmd}', 'v', 'v_{cmd}', 'Location', 'best'); title('속도');
end
