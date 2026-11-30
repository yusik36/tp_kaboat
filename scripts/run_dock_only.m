function R = run_dock_only(target, T)
%RUN_DOCK_ONLY  가제보에서 HoldWP1 -> Dock -> (Search 들어가면 끝) 만 돌림. 도킹 표식·베이 선택 시험용
%   target : {'색','모양'}  예) {'blue','square'} 서쪽 베이, {'green','circle'} 가운데, {'red','triangle'} 동쪽
%   T      : 시뮬레이션 시간 [s] (기본 150)
%   준비: bash run_all.sh 로 띄운 뒤 MATLAB:  setup; R = run_dock_only({'blue','square'});
%         배를 WP1 유지점(동 -3, 북 10, 북향)으로 먼저 순간이동함 (goto.sh, 채점 주행이 아님)
%   끝나면 Start_seg·지정 표식을 setup 값으로 되돌림
if nargin < 1 || isempty(target), target = {'green','circle'}; end
if nargin < 2, T = 150; end
mdl = 'tp_mission_vrx';
truth = {'blue','square'; 'green','circle'; 'red','triangle'};        % 월드: 서 · 가운데 · 동
want = find(strcmp(truth(:,1), target{1}) & strcmp(truth(:,2), target{2}));
if isempty(want), want = 0; end                                         % 월드에 없는 조합 (못 찾아야 맞음)

G = evalin('base', 'G');  G0 = G;
G.dock_color = find(strcmp(target{1}, {'red','green','blue','yellow','orange'}));
G.dock_shape = find(strcmp(target{2}, {'triangle','circle','square'}));
assignin('base', 'G', G);
assignin('base', 'Start_seg', 2);
c = onCleanup(@() restore(G0));

system('wsl -d Ubuntu-22.04 -- bash -lc "export GZ_PARTITION=hy1; bash ~/capstone_ws/Capstone-Design/1_2026-2학기_강의자료/60-텀프로젝트/TP_haeyang/goto.sh -- -3 10 90 >/dev/null 2>&1"');
pause(2);
if ~bdIsLoaded(mdl), load_system(mdl); end
st0 = get_param(mdl, 'StopTime');
set_param(mdl, 'StopTime', num2str(T));
c2 = onCleanup(@() set_param(mdl, 'StopTime', st0));
fprintf('\n=== 도킹 단독: 지정 %s %s (정답 베이 %d) ===\n', target{:}, want);
out = sim(mdl);
assignin('base', 'out', out);
R = check_mission(out.log_tp, sprintf('도킹 단독 %s %s (순간이동, 채점 아님)', target{:}));
D = squeeze(out.log_tp.Data);  t = out.log_tp.Time;
if size(D, 1) ~= numel(t), D = D.'; end
m = D(:, 2);
R.bay = max(D(:, 4));
R.want = want;
i3 = find(m == 3);  i6 = find(m == 6);  i7 = find(m == 7);
R.t_select = numel(i3)*0.05;
R.dk_conf = max(D(:, 40));
if ~isempty(i7)
    b = max(R.bay, 1);
    R.inbay_err = hypot(D(i7(end), 28) - G.inbay(b,1), D(i7(end), 29) - G.inbay(b,2));
else
    R.inbay_err = NaN;
end
if ~isempty(i6)
    e = abs(angle(exp(1j*(D(i6, 8) - G.psi_dock))))*180/pi;
    R.crab_psi_max = max(e);  R.crab_u_max = max(abs(D(i6, 9)));
else
    R.crab_psi_max = NaN;  R.crab_u_max = NaN;
end
R.dock_ok = R.bay == want && ~isempty(i7) && ~bitand(uint16(D(end, 5)), uint16(4));
fprintf('  결정 베이 %d (정답 %d) %s, DockSelect %.1f s, 표 %d\n', R.bay, want, ...
        ternary(R.bay == want, '맞음', '틀림'), R.t_select, R.dk_conf);
fprintf('  옆걸음: 최대 자세오차 %.2f° (5), 최대 |u| %.3f (0.25), 베이 안 정지점 오차(참값) %.2f m, Dock fail %d\n', ...
        R.crab_psi_max, R.crab_u_max, R.inbay_err, bitand(uint16(D(end, 5)), uint16(4)) > 0);
end

function restore(G0)
assignin('base', 'G', G0);
assignin('base', 'Start_seg', 0);
end

function s = ternary(c, a, b)
if c, s = a; else, s = b; end
end
