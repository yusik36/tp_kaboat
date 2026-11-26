function R = run_avoid_only(T, coarse_enu)
%RUN_AVOID_ONLY  가제보에서 HoldWP2 -> Avoid -> Finish 만 돌림 (전 구간 10 분 대신 약 3~4 분). 회피 튜닝용
%   coarse_enu (선택): 회피기 경유점 [동 북; ...] 을 이번 시행에만 바꿈 (경유점 줄이기 시험). 끝나면 setup 값으로 되돌림
%     예) 진입·종료 게이트만: run_avoid_only(300, [-20 -14; -30 -15; -70 -39; -76 -39])
%   준비: bash run_all.sh 로 띄우고, WSL 에서 goto.sh -- -20 -10 180 (WP2 유지점, 부표 북쪽 4 m) 로 옮긴 뒤 바로
%         (goto.sh wp2 는 배를 WP2 부표 위에 놓아 접촉이 세어짐. 11-26 첫 시험에서 접촉 3 회가 이것)
%         MATLAB:  setup; R = run_avoid_only;
%   채점 주행이 아님 (순간이동). 끝나면 Start_seg 를 0 으로 되돌림
if nargin < 1, T = 300; end
mdl = 'tp_mission_vrx';
assignin('base', 'Start_seg', 5);
c = onCleanup(@() assignin('base', 'Start_seg', 0));
if nargin >= 2 && ~isempty(coarse_enu)
    G = evalin('base', 'G');
    G0 = G;
    G.avoid_coarse = [coarse_enu(:,2), coarse_enu(:,1)];     % ENU (동, 북) -> NED (북, 동)
    assignin('base', 'G', G);
    c2 = onCleanup(@() assignin('base', 'G', G0));
    fprintf('이번 시행 경유점 %d 개 (ENU): %s\n', size(coarse_enu, 1), mat2str(coarse_enu));
end
if ~bdIsLoaded(mdl), open_system(mdl); end
set_param(mdl, 'SimulationCommand', 'start');
t0 = tic;
while toc(t0) < T && ~strcmp(get_param(mdl, 'SimulationStatus'), 'stopped'), pause(2); end
if ~strcmp(get_param(mdl, 'SimulationStatus'), 'stopped')
    set_param(mdl, 'SimulationCommand', 'stop');
end
pause(3);
out = evalin('base', 'out');
R = check_mission(out.log_tp, '장애물 구간 단독 (순간이동, 채점 아님)');
D = squeeze(out.log_tp.Data);  t = out.log_tp.Time;
if size(D, 1) ~= numel(t), D = D.'; end
g6 = D(:, 1) == 6;
if any(g6)
    R.t_avoid = t(find(g6, 1, 'last')) - t(find(g6, 1));
    R.oa_frac = mean(D(g6, 34));
    xe = D(g6, 29);  yn = D(g6, 28);                 % 참값 ENU
    inb = xe < -30 & xe > -70;
    R.fence_min = min([yn(inb) + 46; -8 - yn(inb)]);
    fprintf('  Avoid %.1f s, 회피 침로 사용 %.0f %%, 회피기 붙음 %d, 경계선까지 최소 %.2f m (선체 중심)\n', ...
            R.t_avoid, 100*R.oa_frac, max(D(g6, 35)), R.fence_min);
end
end
