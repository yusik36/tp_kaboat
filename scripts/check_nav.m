function R = check_nav(log_nav)
%CHECK_NAV  tp_nav_test 기록으로 Navigation 출력을 검증
%   1. u v r: 참값 위치를 미분해 선체 좌표로 돌린 값과 비교 → twist 좌표계 가정 확인
%   2. GPS 위치 x_n y_n: 참값 x_true y_true 와 오차
%   합격 기준(초안): u·v RMS 차 < 0.1 m/s, r RMS 차 < 2 deg/s, GPS 위치 RMS 오차 < 0.5 m
%   v 부호가 반대면 RMS 차 대신 '부호 반대' 상관이 크게 나옴

t = log_nav.Time;  D = squeeze(log_nav.Data);
if size(D, 1) ~= numel(t), D = D.'; end
ok = D(:, 9) > 0.5;
t = t(ok);  D = D(ok, :);
[x_n, y_n, psi, u, v, r, xt, yt] = deal(D(:,1), D(:,2), D(:,3), D(:,4), D(:,5), D(:,6), D(:,7), D(:,8));

% 참값 위치 미분 (중앙차분) → NED 속도 → 선체 좌표
dt = gradient(t);
xd = gradient(xt) ./ dt;   yd = gradient(yt) ./ dt;
u_ref =  xd .* cos(psi) + yd .* sin(psi);
v_ref = -xd .* sin(psi) + yd .* cos(psi);
r_ref = gradient(unwrap(psi)) ./ dt;

% 가제보 메시지가 Simulink 한 스텝보다 드물게 오면 미분값이 튐 → 0.5 s 이동평균
w = max(1, round(0.5 / median(diff(t))));
sm = @(s) movmean(s, w);
u_ref = sm(u_ref);  v_ref = sm(v_ref);  r_ref = sm(r_ref);

rms_ = @(e) sqrt(mean(e.^2));
R.u_rms  = rms_(u - u_ref);
R.v_rms  = rms_(v - v_ref);
R.r_rms  = rad2deg(rms_(r - r_ref));
cc = @(a, b) subsref(corrcoef(a, b), struct('type', '()', 'subs', {{1, 2}}));  % 통계 툴박스 없이
R.v_corr = cc(v, v_ref);
R.r_corr = cc(r, r_ref);
R.gps_rms = rms_(hypot(x_n - xt, y_n - yt));
R.u_max = max(abs(u));  R.v_max = max(abs(v));  R.r_max = rad2deg(max(abs(r)));

fprintf('\n=== Navigation 검증 (유효 샘플 %d 개, %.1f s) ===\n', numel(t), t(end) - t(1));
fprintf('  u   RMS 차 %.3f m/s   (최대 |u| %.2f)\n', R.u_rms, R.u_max);
fprintf('  v   RMS 차 %.3f m/s   (최대 |v| %.2f)   상관 %.2f\n', R.v_rms, R.v_max, R.v_corr);
fprintf('  r   RMS 차 %.2f deg/s (최대 |r| %.1f) 상관 %.2f\n', R.r_rms, R.r_max, R.r_corr);
fprintf('  GPS 위치 RMS 오차 %.3f m\n', R.gps_rms);
pass = R.u_rms < 0.1 && R.v_rms < 0.1 && R.r_rms < 2 && R.gps_rms < 0.5;
fprintf('  판정: %s\n', ternary(pass, '통과', '불합격 (위 숫자 확인)'));
R.pass = pass;

figure('Name', 'check_nav');
subplot(3,1,1); plot(t, u, t, u_ref, '--'); ylabel('u [m/s]'); legend('Nav', '참값 미분'); grid on
subplot(3,1,2); plot(t, v, t, v_ref, '--'); ylabel('v [m/s]'); grid on
subplot(3,1,3); plot(t, rad2deg(r), t, rad2deg(r_ref), '--'); ylabel('r [deg/s]'); xlabel('t [s]'); grid on
end

function s = ternary(c, a, b)
if c, s = a; else, s = b; end
end
