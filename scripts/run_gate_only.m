function R = run_gate_only(T)
%RUN_GATE_ONLY  가제보에서 GateRun 만 보고 멈춤 (전 구간 10 분 대신 75 s). 게이트 인지 튜닝용
%   bash run_all.sh 로 띄운 직후 MATLAB 에서:  setup; R = run_gate_only;
%   보는 것: GateRun 시간, 인지 침로 사용 비율, 인지 통과 수, 선체-부표 최소 이격(근사), 게이트별 횡오차
if nargin < 1, T = 75; end
mdl = 'tp_mission_vrx';
if ~bdIsLoaded(mdl), open_system(mdl); end
set_param(mdl, 'SimulationCommand', 'start');
t0 = tic;
while toc(t0) < T && ~strcmp(get_param(mdl, 'SimulationStatus'), 'stopped'), pause(2); end
set_param(mdl, 'SimulationCommand', 'stop');
pause(3);
out = evalin('base', 'out');
D = squeeze(out.log_tp.Data);  t = out.log_tp.Time;
if size(D, 1) ~= numel(t), D = D.'; end
ok = D(:, 27) > 0.5;  D = D(ok, :);  t = t(ok);
g1 = D(:, 1) == 1;
GX = [0 2.6 2.6 0 -2.6 -2.6];  GY = [-26 -20.5 -15 -9.5 -4 1.5];
B = [GX' + 4.5, GY'; GX' - 4.5, GY'];
e = D(g1, 29);  n = D(g1, 28);  tt = t(g1);               % 참값 위치 (ENU)
d = arrayfun(@(i) min(hypot(B(:,1) - e(i), B(:,2) - n(i))), 1:numel(e));
[dm, im] = min(d);
R.t_gate = tt(end) - tt(1);
R.percep = mean(D(g1, 31));
%  GateRun 은 알려진 게이트선(북 1.5)으로 끝나고 인지 카운트는 0.1~0.2 m 늦게 올라감 -> 끝나고 2 s 뒤까지 봄
ie = min(find(g1, 1, 'last') + 40, numel(t));
R.npass = max(D(1:ie, 32));
R.clear_hull = dm - 0.75 - 1.2;                          % 부표 반지름·선체 반폭을 뺀 근사
R.lat = zeros(1, 6);
for k = 1:6, [~, j] = min(abs(n - GY(k)));  R.lat(k) = e(j) - GX(k); end
R.contacts = max(D(:, 30));
fprintf('GateRun %.1f s, 인지 사용 %.0f %%, 인지 통과 %d, 선체-부표 최소 %.2f m (t=%.1f 동 %.2f 북 %.2f), 접촉 %d\n', ...
        R.t_gate, 100*R.percep, R.npass, R.clear_hull, tt(im), e(im), n(im), R.contacts);
fprintf('  게이트별 횡오차 (동+): %s m\n', mat2str(round(R.lat, 2)));
end
