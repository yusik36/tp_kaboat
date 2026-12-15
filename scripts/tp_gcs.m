function out = tp_gcs(v, t)
%TP_GCS  임무 GCS: 위성지도 위 항적·선체·선수 방향, 임무 상태판, 지령 대 실제 그래프 넷 (모니터링 전용)
%
%   모델의 GCS 블록이 제어 주기마다 부름      tp_gcs(v, t)
%   모델 InitFcn 이 실행 전에 창을 세움        tp_gcs('init', 모델이름)
%   그림 핸들                                  f = tp_gcs()
%   지금까지 기록                              S = tp_gcs('result')
%
%   v 의 순서 (add_gcs.m 의 Mux 와 같음. 순서가 곧 계약)
%     1 x_n  2 y_n  3 psi  4 u  5 v  6 r  7 FL  8 FR  9 FB
%     10 x_ref  11 y_ref  12 psi_ref  13 u_cmd  14 v_cmd
%     15 seg  16 mode  17 k  18 bay  19 fail  20 nav_ok  21 contacts  22 pos_mode
%     23 sb_col (본 색 1 빨강 2 초록 3 노랑)  24 orb_dir (+1 시계)  25 orbit_deg  26 dk_conf (지정 표식 표 수)
%
%   채점 대응
%     D1 위성지도 위 실시간 항적  D2 선체 모양이 실제 선수각으로 돎  D3 지금 구간·동작 이름 (Stateflow 와 같은 이름)
%     D4 psi_cmd vs psi   D5 u_cmd vs u   D6 v_cmd vs v   D7 x_cmd·y_cmd vs x·y  (주행 중 실시간)
%   규정 4.2(12): GCS 는 모니터링 전용. 조종 버튼·키 입력을 두지 않음
%     예외는 가산 F1 의 LLM 띠 하나 (12-02 사용자 결정). 버튼으로 끄면 입력이 막히고, 기본은 꺼짐(setup.m llm_live)
%     켜면 자연어 지시 -> LLM 해석 -> 운용자가 결과를 보고 [적용]. 바꿀 수 있는 것은 도킹 지정 표식뿐이고
%     베이를 고른 뒤에는 반영되지 않음. 채점 주행에서는 꺼 둠 (주행 중 수동 개입은 실격 조항)
%
%   반환 (GCS 블록 출력, 태그 llm_cmd -> DockIn): [seq valid color shape ai_flags]
%     ai_flags 비트 1 = F2 VLM (같은 값을 /tp/ai_flags 로 파이썬 노드에도 보냄, 노드 상태는 /tp/ai_status)
%              비트 2 = F3 음성 켜짐 (tp_voice_node 가 STT 모델을 올림, 상태 /tp/voice_status)
%              비트 3 = F3 음성 "정지" -> 제자리 유지 (build_mission VoiceHold). "재개" 나 음성 끔으로 풀림
%   가산 F3 음성: [음성] 켬 -> [말하기] -> 마이크 3 s -> logs/voice/*.wav -> /tp/voice_wav -> STT -> /tp/voice_text
%     -> tp_voice_intent (정지·재개는 규칙, 표식 변경은 F1 LLM) -> 실행. 못 알아들으면 아무것도 바꾸지 않음
%     시험용: tp_gcs('wav', 'logs/voice/x.wav') 는 녹음 대신 그 파일을 보냄. 기록 logs/voice_log.jsonl
%     시연용 (12-15): tp_gcs('talkfile', 'C:\...\x.wav') 는 [말하기]를 누른 것과 같게 3 s 녹음을 돌리고,
%       끝날 때 마이크 소리 대신 그 파일(사람 목소리 녹음)을 씀. 마이크 장치는 base 변수 tp_mic (이름 일부, 없으면 기본 장치)
%     seq 는 적용할 때마다 1 씩 늘고, valid = 1 이면 DockIn 이 setup 의 지정 표식 대신 color·shape 를 씀
%
%   출처: 강의 저장소 TP_manual/TP_gcs.m (지도·선체·기록·녹화). 조종 부분을 빼고 상태판과 지령 그래프를 넣음

persistent G

if nargin == 0
    out = [];
    if ~isempty(G) && isvalid(G.fig), out = G.fig; end
    return
end
if ischar(v) || isstring(v)
    switch char(v)
        case 'init'
            G = build(char(t));
            if nargout, out = G.fig; end
        case 'result'
            out = result(G);
        case 'ui'                                % LLM 띠 버튼 (콜백)
            if ~isempty(G) && isvalid(G.fig), G = llm_ui(G, char(t)); end
        case 'talkfile'                          % 시연: [말하기] 누름 + 녹음 끝에 이 파일로 바꿔 넣음
            if ~isempty(G) && isvalid(G.fig), G.inject = char(t); G = llm_ui(G, 'talk'); end
        case 'wav'                               % 가산 F3 시험: 녹음 대신 이 wav 를 STT 에 보냄
            if ~isempty(G) && isvalid(G.fig), G = send_wav(G, char(t)); end
    end
    return
end

out = zeros(1, 5);
if isempty(G) || ~isvalid(G.fig), return; end    % init 하지 않은 실행(오프라인 일괄 등)은 그리지 않음
out = [G.cmd G.flags];
v = double(v(:)).';
if v(20) < 0.5, return; end                      % 첫 메시지 전
G.mode = round(v(16));

G.n = G.n + 1;
if G.n > size(G.D, 1), G.D(end + 5000, 1) = 0; end
G.D(G.n, :) = [t, v];

% 위치유지 판정 (채점 기준 그대로: 부표 중심 5 m, 0.1 m/s, 5 s)
dt = t - G.tPrev;   G.tPrev = t;
U  = hypot(v(4), v(5));
for k = 1:2
    d = hypot(v(1) - G.wp(k, 1), v(2) - G.wp(k, 2));
    G.dist(k) = d;
    if d <= 5 && U <= 0.1, G.hold(k) = G.hold(k) + max(dt, 0); else, G.hold(k) = 0; end
    if G.hold(k) >= 5 && isnan(G.done(k)), G.done(k) = t; end
end
if v(15) >= 1 && isnan(G.tStart), G.tStart = t; end
if v(15) >= 7 && isnan(G.tEnd), G.tEnd = t; end

if t - G.tDraw < G.every, return; end
G.tDraw = t;
G = poll_ai(G);
draw(G, v, t);
drawnow limitrate

rec = getappdata(0, 'tp_rec');                   % 녹화: setappdata(0,'tp_rec',struct('dir',폴더,'every',2))
if isstruct(rec) && t - G.tRec >= rec.every
    if ~isfinite(G.tRec) && ~isfolder(rec.dir), mkdir(rec.dir); end
    G.tRec = t;
    fr = getframe(G.fig);  im = fr.cdata;
    if size(im, 2) > 2000, im = im(1:2:end, 1:2:end, :); end
    imwrite(im, fullfile(rec.dir, sprintf('gcs_%013.0f_%07.1f.jpg', ...
            double(java.lang.System.currentTimeMillis()), t)), 'Quality', 90);
end
end

% =====================================================================
function G = build(mdl)
G.mdl   = mdl;
G.lat0  = base_or('lat0', 35.1862095);
G.lon0  = base_or('lon0', 128.5665903);
G.every = base_or('gcs_every', 0.5);             % 다시 그리는 간격 [s] (6주차 실측: 0.25 s 는 못 따라감)
G.win   = base_or('gcs_window', 120);
G.scale = 3.0;
[G.dLat, G.dLon] = deg_per_m(G.lat0);
G.D = zeros(20000, 27);   G.n = 0;
G.tPrev = 0;  G.tDraw = -inf;  G.tRec = -inf;  G.tStart = NaN;  G.tEnd = NaN;
G.hold = [0 0];  G.done = [NaN NaN];  G.dist = [NaN NaN];
G.wp = [10 0; -14 -20];                          % 위치유지 부표 (북, 동)
G.segName  = {'Init','GateRun','HoldWP1','Dock','Search','HoldWP2','Avoid','Finish'};
G.modeName = {'Init','GateFollow','Hold','DockSelect','DockApproach','DockAlign','DockCrab', ...
              'DockHold','DockExit','SearchGo','SearchOrbit','Hold','Avoid','Finish'};
G.color = {'빨강','초록','노랑'};
Gb = base_or('G', struct());          % setup.m 의 지정 도킹 표식 (dock_target, 출발 전 지시가 반영된 값)
G.cn = {'빨강','초록','파랑','노랑','주황'};  G.sn = {'삼각형','원','네모'};
G.target = [0 0];
if isfield(Gb, 'dock_color') && isfield(Gb, 'dock_shape'), G.target = [Gb.dock_color Gb.dock_shape]; end
G.dockTarget = target_name(G, G.target);
G.orderTarget = G.dockTarget;          % 출발 전 지시가 정한 표식 (주행 중 바꿔도 이 줄은 그대로)
% 가산 F1: LLM 띠 상태
G.cmd = zeros(1, 4);                  % [seq valid color shape] -> DockIn
G.live = logical(base_or('llm_live', false));
G.pending = [];  G.mode = 0;
G.order = base_or('mission', struct('text', ''));
% 가산 AI 기능 켜기 (12-02 사용자 결정: 기본은 미션 모드, GCS 버튼으로 켤 때만 개입)
%   G.flags 비트: 4 (값 8) = F4 residual RL 끔 (기본 0 = 켬). 1 = F2 VLM 도킹 표식 판정. /tp/ai_flags 로 파이썬 노드에, GCS 블록 출력 5 번째로 Simulink 에 감
G.flags = 0;  G.vlmSt = 0;  G.ros = [];
G.voiceSt = 0;  G.vSeen = '';  G.vN = 0;  G.rec = [];  G.inject = '';
G.root = fileparts(fileparts(mfilename('fullpath')));
if contains(mdl, 'vrx')
    try
        G.ros.node = ros2node(sprintf('/tp_gcs_%d', randi(9999)));
        G.ros.pub  = ros2publisher(G.ros.node, '/tp/ai_flags', 'std_msgs/Int32');
        G.ros.sub  = ros2subscriber(G.ros.node, '/tp/ai_status', 'std_msgs/Int32');
        G.ros.msg  = ros2message(G.ros.pub);
        G.ros.vpub = ros2publisher(G.ros.node, '/tp/voice_wav', 'std_msgs/String');
        G.ros.vsub = ros2subscriber(G.ros.node, '/tp/voice_text', 'std_msgs/String');
        G.ros.vst  = ros2subscriber(G.ros.node, '/tp/voice_status', 'std_msgs/Int32');
    catch e
        warning('tp:gcs', 'GCS ROS 연결 실패 (VLM 버튼 꺼둠): %s', e.message);
        G.ros = [];
    end
end

delete(findall(0, 'Type', 'figure', 'Tag', 'tp_gcs'));
scr = get(0, 'ScreenSize');
w = min(1500, scr(3) - 60);   h = min(880, scr(4) - 120);
G.fig = figure('Name', 'tp_kaboat GCS (모니터링 전용)', 'NumberTitle', 'off', 'Tag', 'tp_gcs', ...
               'Color', 'w', 'Position', [scr(3) - w - 20, 60, w, h]);

% --- 위성지도 ---------------------------------------------------------
G.gx = geoaxes(G.fig, 'Position', [0.075 0.315 0.440 0.630]);   % 12-02: 아래 LLM 띠 자리만큼 올림
for b = {'satellite', 'topographic', 'streets-light', 'none'}
    try, geobasemap(G.gx, b{1}); drawnow; G.basemap = b{1}; break; catch, end
end
hold(G.gx, 'on');
[la, lo] = ll(G, [-55 40], [-85 25]);
geolimits(G.gx, la, lo);
G.gx.LatitudeLabel.String = '';   G.gx.LongitudeLabel.String = '';
% 임무 지점: 위치유지 링, 탐색 부표, 장애물 구간 경계
th = linspace(0, 2*pi, 73);
for k = 1:2
    [rla, rlo] = ll(G, G.wp(k, 1) + 5*cos(th), G.wp(k, 2) + 5*sin(th));
    G.hRing(k) = geoplot(G.gx, rla, rlo, '-', 'Color', [1.00 0.60 0.15], 'LineWidth', 1.6);
end
bu = [28 -31; 23 -57; 7 -42];  bc = [1 0.2 0.2; 0.2 0.9 0.3; 1 0.9 0.1];
for k = 1:3
    [bla, blo] = ll(G, bu(k,1), bu(k,2));
    geoplot(G.gx, bla, blo, 'o', 'MarkerSize', 7, 'MarkerFaceColor', bc(k,:), 'Color', 'k');
end
[fla, flo] = ll(G, [-46 -46 -8 -8 -46], [-70 -30 -30 -70 -70]);
geoplot(G.gx, fla, flo, ':', 'Color', [1 1 0], 'LineWidth', 1.2);
[dla, dlo] = ll(G, [22.5 29.8 29.8 22.5], [-13.2 -13.2 13.2 13.2]);
geoplot(G.gx, dla, dlo, '-', 'Color', [0.3 0.6 1], 'LineWidth', 2);
G.hTrail = geoplot(G.gx, NaN, NaN, '-', 'Color', [1.00 0.90 0.10], 'LineWidth', 2.2);
G.hRef   = geoplot(G.gx, NaN, NaN, '+', 'Color', [1 0.3 1], 'MarkerSize', 10, 'LineWidth', 2);
G.hHull  = geoplot(G.gx, NaN, NaN, '-', 'Color', [0.10 0.95 1.00], 'LineWidth', 2.2);
G.hHead  = geoplot(G.gx, NaN, NaN, '-', 'Color', [1.00 0.20 0.20], 'LineWidth', 2.0);
title(G.gx, '노랑 항적 · 하늘색 선체 · 빨강 선수 방향 · 분홍 + 위치 지령');

% --- 오른쪽 그래프 넷: 지령(점선) 대 실제(실선) -----------------------
x0 = 0.585;  wd = 0.385;  ht = 0.170;  yb = [0.775 0.545 0.315 0.075];
ttl = {'D4 선수각 \psi [deg]  (실선 실제 · 점선 지령, ±180 에서 접음)', ...
       'D5 전진속도 u [m/s]', 'D6 횡속도 v [m/s]', 'D7 위치 [m]  (북 x · 동 y)'};
for k = 1:4
    G.ax(k) = axes('Parent', G.fig, 'Position', [x0 yb(k) wd ht]); %#ok<LAXES>
    hold(G.ax(k), 'on');  grid(G.ax(k), 'on');  box(G.ax(k), 'on');
    title(G.ax(k), ttl{k}, 'FontSize', 10);
end
xlabel(G.ax(4), '시간 [s]');
rd = [0.86 0.08 0.08];  bl = [0.11 0.31 0.85];  gr = [0.05 0.58 0.53];
G.hPsi  = plot(G.ax(1), NaN, NaN, '-', 'Color', rd, 'LineWidth', 1.5);
G.hPsiC = plot(G.ax(1), NaN, NaN, '--', 'Color', [0 0 0], 'LineWidth', 1.1);
G.hU    = plot(G.ax(2), NaN, NaN, '-', 'Color', rd, 'LineWidth', 1.5);
G.hUC   = plot(G.ax(2), NaN, NaN, '--', 'Color', [0 0 0], 'LineWidth', 1.1);
G.hV    = plot(G.ax(3), NaN, NaN, '-', 'Color', rd, 'LineWidth', 1.5);
G.hVC   = plot(G.ax(3), NaN, NaN, '--', 'Color', [0 0 0], 'LineWidth', 1.1);
G.hX    = plot(G.ax(4), NaN, NaN, '-', 'Color', bl, 'LineWidth', 1.5);
G.hXC   = plot(G.ax(4), NaN, NaN, '--', 'Color', bl, 'LineWidth', 1.0);
G.hY    = plot(G.ax(4), NaN, NaN, '-', 'Color', gr, 'LineWidth', 1.5);
G.hYC   = plot(G.ax(4), NaN, NaN, '--', 'Color', gr, 'LineWidth', 1.0);
legend(G.ax(4), {'x 북', 'x 지령', 'y 동', 'y 지령'}, 'Location', 'northwest', 'FontSize', 8);
set(G.ax(1), 'YLim', [-200 200], 'YTick', -180:90:180);

% --- 임무 상태판 (조종 버튼 자리) ---------------------------------------
axS = axes('Parent', G.fig, 'Position', [0.015 0.012 0.505 0.180], 'XLim', [0 1], 'YLim', [0 1], ...
           'XTick', [], 'YTick', [], 'Box', 'on', 'Color', [0.97 0.98 1.00]);
G.txtMode = text(axS, 0.02, 0.87, '대기', 'FontName', 'Malgun Gothic', 'FontSize', 18, ...
                 'FontWeight', 'bold', 'Color', [0.20 0.10 0.60], 'Interpreter', 'none');
G.txt = text(axS, 0.02, 0.73, '', 'FontName', 'Malgun Gothic', 'FontSize', 9.5, ...
             'Interpreter', 'none', 'VerticalAlignment', 'top');

% --- 가산 F1: LLM 띠 (출발 전 지시 표시 + 주행 중 지시. 버튼으로 끄고 켬) ----------
P = uipanel(G.fig, 'Units', 'normalized', 'Position', [0.015 0.197 0.505 0.072], ...
            'BackgroundColor', [0.96 0.96 0.93], 'BorderType', 'line', 'HighlightColor', [0.6 0.6 0.5]);
f = {'FontName', 'Malgun Gothic', 'FontSize', 9, 'Units', 'normalized'};
cb = @(a) @(~, ~) tp_gcs('ui', a);
G.uiLive  = uicontrol(P, 'Style', 'togglebutton', f{:}, 'Position', [0.005 0.52 0.10 0.44], ...
                      'Value', G.live, 'Callback', cb('live'));
G.uiVlm   = uicontrol(P, 'Style', 'togglebutton', f{:}, 'Position', [0.110 0.52 0.115 0.44], ...
                      'Value', 0, 'Callback', cb('vlm'));
G.uiVoice = uicontrol(P, 'Style', 'togglebutton', f{:}, 'Position', [0.230 0.52 0.105 0.44], ...
                      'Value', 0, 'Callback', cb('voice'));
G.uiTalk  = uicontrol(P, 'Style', 'pushbutton', f{:}, 'Position', [0.340 0.52 0.075 0.44], ...
                      'String', '말하기', 'Callback', cb('talk'));
G.uiRl    = uicontrol(P, 'Style', 'togglebutton', f{:}, 'Position', [0.420 0.52 0.080 0.44], ...
                      'Value', ~bitget(G.flags, 4), 'Callback', cb('rl'));
G.uiEdit  = uicontrol(P, 'Style', 'edit', f{:}, 'Position', [0.505 0.52 0.245 0.44], ...
                      'HorizontalAlignment', 'left', 'String', '', 'Callback', cb('parse'));
G.uiParse = uicontrol(P, 'Style', 'pushbutton', f{:}, 'Position', [0.755 0.52 0.115 0.44], ...
                      'String', 'LLM 해석', 'Callback', cb('parse'));
G.uiApply = uicontrol(P, 'Style', 'pushbutton', f{:}, 'Position', [0.875 0.52 0.12 0.44], ...
                      'String', '적용', 'Callback', cb('apply'));
G.uiMsg   = uicontrol(P, 'Style', 'text', f{:}, 'Position', [0.005 0.04 0.99 0.42], ...
                      'HorizontalAlignment', 'left', 'BackgroundColor', [0.96 0.96 0.93], 'String', order_line(G));
G = llm_ui(G, 'refresh');
drawnow
end

% =====================================================================
% 가산 F1: LLM 띠 동작
function G = llm_ui(G, a)
switch a
    case 'live'
        G.live = logical(get(G.uiLive, 'Value'));
        G.pending = [];
        if G.live
            set(G.uiMsg, 'String', 'LLM 켜짐: 지시를 쓰고 [LLM 해석] -> 결과를 확인하고 [적용]. 바꿀 수 있는 것은 도킹 지정 표식뿐');
            % 모델 적재(첫 호출 약 50 s)는 여기서 하지 않음: 주행 중이면 그동안 시뮬레이션이 멈춤. setup 이 미리 올려 둠
        else
            set(G.uiMsg, 'String', sprintf('LLM 꺼짐 (모니터링 전용). 지금 지정 표식 %s.  %s', G.dockTarget, order_line(G)));
        end
    case 'parse'
        if ~G.live, return, end
        s = strtrim(get(G.uiEdit, 'String'));
        if isempty(s), return, end
        set(G.uiMsg, 'String', 'LLM 해석 중 ...');  drawnow
        [c, info] = tp_llm_command(s);
        G.pending = [];
        src = info.source;  if ~strcmp(src, 'llm'), src = ['규칙 (LLM 실패: ' info.err ')']; end
        if ~c.valid
            set(G.uiMsg, 'String', sprintf('거부 [%s, %.2f s]: 임무 지령으로 바꿀 수 없는 지시', src, info.latency));
            return
        end
        tg = G.target;
        ci = find(strcmp(c.dock_color, {'red','green','blue','yellow','orange'}));  if ~isempty(ci), tg(1) = ci; end
        si = find(strcmp(c.dock_shape, {'triangle','circle','square'}));             if ~isempty(si), tg(2) = si; end
        note = '';
        if c.start_seg >= 0, note = '  (시작 구간은 출발 전 지시로만 바꿈: 무시)'; end
        if isequal(tg, G.target)
            set(G.uiMsg, 'String', sprintf('바뀌는 것 없음 [%s, %.2f s]%s', src, info.latency, note));
            return
        end
        G.pending = tg;
        set(G.uiMsg, 'String', sprintf('해석 [%s, %.2f s]: 도킹 표식 %s -> %s%s.  맞으면 [적용]', ...
            src, info.latency, G.dockTarget, target_name(G, tg), note));
    case 'apply'
        if ~G.live || isempty(G.pending), return, end
        if G.mode >= 4
            set(G.uiMsg, 'String', '이미 베이를 골라 도킹 중이거나 지나감: 반영하지 않음');
            G.pending = [];  return
        end
        G.target = G.pending;  G.pending = [];
        G.cmd = [G.cmd(1) + 1, 1, G.target];
        G.dockTarget = target_name(G, G.target);
        set(G.uiMsg, 'String', sprintf('적용 #%d: 도킹 지정 표식 %s (DockIn 표를 지우고 다시 셈)', G.cmd(1), G.dockTarget));
    case 'vlm'                                   % 가산 F2: 도킹 표식 색·모양을 VLM 이 판정 (판 위치는 OpenCV 그대로)
        if isempty(G.ros), return, end
        G.flags = bitset(G.flags, 1, get(G.uiVlm, 'Value'));
        send_flags(G);
        if bitget(G.flags, 1)
            set(G.uiMsg, 'String', 'VLM 켬: 도킹 표식 색·모양을 VLM 이 판정. 모델 적재(처음 약 50 s) 동안은 OpenCV 판정으로 메움');
        else
            set(G.uiMsg, 'String', 'VLM 끔: OpenCV 판정으로 돌아감, VLM 은 메모리에서 내림');
        end
    case 'rl'                                    % 가산 F4: 위치유지 residual RL. 기본 켬, 누르면 PID 단독 (비트 4 = 끔)
        G.flags = bitset(G.flags, 4, ~get(G.uiRl, 'Value'));
        send_flags(G);
        if bitget(G.flags, 4)
            set(G.uiMsg, 'String', 'RL 끔: 위치유지(WP1·WP2) 를 PID 단독으로');
        else
            set(G.uiMsg, 'String', 'RL 켬: 위치유지(WP1·WP2) 목표점 2 m 안에서 PID 에 학습 정책 보정력(최대 150 N) 을 더함');
        end
    case 'voice'                                 % 가산 F3: 음성 지령 켜고 끔
        if isempty(G.ros), return, end
        on1 = get(G.uiVoice, 'Value');
        G.flags = bitset(G.flags, 2, on1);
        if on1
            set(G.uiMsg, 'String', '음성 켬: [말하기] 를 누르고 3 s 안에 말함. "정지", "다시 출발", "파란 네모로 가" 등. 처음 STT 적재 수 초');
        else
            msg = '음성 끔: STT 모델을 내림';
            if bitget(G.flags, 3), G.flags = bitset(G.flags, 3, 0); msg = [msg ', 정지를 풀고 임무 계속']; end
            set(G.uiMsg, 'String', msg);
        end
        send_flags(G);
    case 'talk'
        if ~bitget(G.flags, 2), return, end
        if G.voiceSt ~= 1, set(G.uiMsg, 'String', 'STT 가 아직 준비되지 않음 (적재 중이거나 없음)'); return, end
        try
            G.rec = audiorecorder(16000, 16, 1, mic_id());
            set(G.rec, 'StopFcn', @(~, ~) tp_gcs('ui', 'recdone'));
            record(G.rec, 3);
            set(G.uiMsg, 'String', '듣는 중 (3 s) ...');
        catch e
            set(G.uiMsg, 'String', ['마이크를 열 수 없음: ' e.message]);
        end
    case 'recdone'
        if isempty(G.rec), return, end
        y = getaudiodata(G.rec);  G.rec = [];
        if ~isempty(G.inject)                    % 시연: 녹음 파일로 바꿈 (16 kHz 모노)
            [y, fs] = audioread(G.inject);  y = mean(y, 2);
            if fs ~= 16000, y = resample(y, 16000, fs); end
            G.inject = '';
        end
        G.vN = G.vN + 1;
        rel = sprintf('logs/voice/v%03d_%s.wav', G.vN, datestr(now, 'HHMMSS'));
        if ~isfolder(fullfile(G.root, 'logs', 'voice')), mkdir(fullfile(G.root, 'logs', 'voice')); end
        audiowrite(fullfile(G.root, rel), y, 16000);
        G = send_wav(G, rel);
end
on = {'off', 'on'};
set(G.uiLive, 'String', ['LLM ' ifelse(G.live, '켜짐', '꺼짐')], ...
    'BackgroundColor', ifelse(G.live, [0.75 0.95 0.75], [0.90 0.90 0.90]));
set([G.uiEdit G.uiParse G.uiApply], 'Enable', on{G.live + 1});
vt = {'VLM 꺼짐', 'VLM 판정 중', 'VLM 적재 중', 'VLM 없음'};
vc = {[0.90 0.90 0.90], [0.75 0.95 0.75], [1.00 0.95 0.70], [1.00 0.80 0.80]};
st = G.vlmSt;  if ~bitget(G.flags, 1), st = 0; elseif st == 0, st = 2; end
set(G.uiVlm, 'String', vt{st + 1}, 'BackgroundColor', vc{st + 1}, 'Enable', on{~isempty(G.ros) + 1}, ...
    'TooltipString', '가산 F2: 도킹 표식 색·모양 VLM 판정 (가제보판만)');
wt = {'음성 꺼짐', '음성 준비', '음성 적재 중', '음성 없음'};
st = G.voiceSt;  if ~bitget(G.flags, 2), st = 0; elseif st == 0, st = 2; end
lab = wt{st + 1};  bg = vc{st + 1};
if bitget(G.flags, 3), lab = '정지 중'; bg = [1.00 0.55 0.55]; end
set(G.uiVoice, 'String', lab, 'BackgroundColor', bg, 'Enable', on{~isempty(G.ros) + 1}, ...
    'TooltipString', '가산 F3: 음성 지령 (정지=제자리 유지, 재개, 도킹 표식 변경)');
set(G.uiTalk, 'Enable', on{(bitget(G.flags, 2) && st == 1) + 1});
rlon = ~bitget(G.flags, 4);
set(G.uiRl, 'Value', rlon, 'String', ifelse(rlon, 'RL 켜짐', 'RL 꺼짐'), ...
    'BackgroundColor', ifelse(rlon, [0.75 0.95 0.75], [0.90 0.90 0.90]), ...
    'TooltipString', '가산 F4: 위치유지 residual RL (기본 켬, 끄면 PID 단독)');
end

function G = send_wav(G, rel)
if isempty(G.ros), return, end
m = ros2message(G.ros.vpub);  m.data = rel;
send(G.ros.vpub, m);
set(G.uiMsg, 'String', sprintf('받아 적는 중 ... (%s)', rel));
end

function G = voice_act(G, r)
% STT 결과 -> 뜻 풀이 -> 실행. 못 알아들으면 아무것도 바꾸지 않음 (안전 동작)
if ~bitget(G.flags, 2), return, end
[it, info] = tp_voice_intent(r.text, r);
act = 'none';
switch it.kind
    case 'hold'
        G.flags = bitset(G.flags, 3, 1);  act = 'hold';
        msg = sprintf('음성 "%s" -> 정지: 제자리 유지. 풀려면 "다시 출발"', r.text);
    case 'resume'
        if bitget(G.flags, 3)
            G.flags = bitset(G.flags, 3, 0);  act = 'resume';
            msg = sprintf('음성 "%s" -> 재개: 하던 임무를 이어서', r.text);
        else
            msg = sprintf('음성 "%s" -> 재개 (이미 진행 중, 바뀌는 것 없음)', r.text);
        end
    case 'target'
        tg = G.target;
        ci = find(strcmp(it.color, {'red','green','blue','yellow','orange'}));  if ~isempty(ci), tg(1) = ci; end
        si = find(strcmp(it.shape, {'triangle','circle','square'}));             if ~isempty(si), tg(2) = si; end
        if G.mode >= 4
            msg = sprintf('음성 "%s" -> 표식 %s: 이미 베이를 고름, 반영하지 않음', r.text, target_name(G, tg));
        elseif isequal(tg, G.target)
            msg = sprintf('음성 "%s" -> 바뀌는 것 없음 (지금 %s)', r.text, G.dockTarget);
        else
            G.target = tg;  G.cmd = [G.cmd(1) + 1, 1, G.target];  G.dockTarget = target_name(G, tg);  act = 'target';
            msg = sprintf('음성 "%s" -> 도킹 지정 표식 %s (#%d)', r.text, G.dockTarget, G.cmd(1));
        end
    otherwise
        msg = sprintf('못 알아들음 (%s): 지령을 바꾸지 않음. 다시 말해 주세요  ["%s"]', it.why, r.text);
end
send_flags(G);
set(G.uiMsg, 'String', msg);
G = llm_ui(G, 'refresh');
try
    fid = fopen(fullfile(G.root, 'logs', 'voice_log.jsonl'), 'a', 'n', 'UTF-8');
    fprintf(fid, '%s\n', jsonencode(struct('time', datestr(now, 'yyyy-mm-ddTHH:MM:SS'), 't_sim', G.tPrev, ...
        'wav', r.wav, 'text', r.text, 'avg_logprob', r.avg_logprob, 'no_speech_prob', r.no_speech_prob, ...
        'stt_s', r.dt, 'kind', it.kind, 'why', it.why, 'color', it.color, 'shape', it.shape, ...
        'action', act, 'mode', G.mode, 'flags', G.flags, 'parse_s', info.latency)));
    fclose(fid);
catch
end
end

function send_flags(G)
if isempty(G.ros), return, end
G.ros.msg.data = int32(G.flags);
send(G.ros.pub, G.ros.msg);
end

function G = poll_ai(G)
% 그릴 때마다(0.5 s): 플래그를 다시 보냄(노드가 나중에 떠도 맞춰짐), 노드 상태를 받아 버튼에 표시
if isempty(G.ros), return, end
send_flags(G);
m = G.ros.sub.LatestMessage;
st = 0;  if ~isempty(m), st = double(m.data); end
m = G.ros.vst.LatestMessage;
vs = 0;  if ~isempty(m), vs = double(m.data); end
if st ~= G.vlmSt || vs ~= G.voiceSt, G.vlmSt = st; G.voiceSt = vs; G = llm_ui(G, 'refresh'); end
m = G.ros.vsub.LatestMessage;                    % 새 받아쓰기 결과
if ~isempty(m) && ~strcmp(m.data, G.vSeen)
    G.vSeen = m.data;
    try
        G = voice_act(G, jsondecode(m.data));
    catch e
        set(G.uiMsg, 'String', ['음성 처리 오류 (지령 안 바꿈): ' e.message]);
    end
end
end

function s = order_line(G)
o = G.order;
if ~isfield(o, 'text') || isempty(o.text)
    s = sprintf('출발 전 지시 없음 -> 도킹 지정 표식 %s (setup.m)', G.orderTarget);
    return
end
src = o.info.source;  if strcmp(src, 'rule'), src = '규칙 파서'; else, src = 'LLM'; end
if o.cmd.valid
    s = sprintf('출발 전 지시 "%s" -> [%s %.2f s] 도킹 지정 표식 %s', o.text, src, o.info.latency, G.orderTarget);
else
    s = sprintf('출발 전 지시 "%s" -> [%s] 알아듣지 못함, setup.m 값 %s', o.text, src, G.orderTarget);
end
end

function s = target_name(G, tg)
if any(tg < 1), s = '?'; return, end
s = [G.cn{min(tg(1), 5)} ' ' G.sn{min(tg(2), 3)}];
end

function y = ifelse(c, a, b)
if c, y = a; else, y = b; end
end

% =====================================================================
function draw(G, v, t)
D = G.D(1:G.n, :);  tv = D(:, 1);
[la, lo] = ll(G, D(:, 2), D(:, 3));
set(G.hTrail, 'LatitudeData', la, 'LongitudeData', lo);
L = 2.45*G.scale;  Bh = 1.23*G.scale;
bx = L*[-1 -1 0.45 1 0.45 -1];  by = Bh*[1 -1 -1 0 1 1];
c = cos(v(3));  s = sin(v(3));
[hla, hlo] = ll(G, v(1) + bx*c - by*s, v(2) + bx*s + by*c);
set(G.hHull, 'LatitudeData', hla, 'LongitudeData', hlo);
[dla, dlo] = ll(G, v(1) + [0 2.4*L]*c, v(2) + [0 2.4*L]*s);
set(G.hHead, 'LatitudeData', dla, 'LongitudeData', dlo);
if v(22) > 0.5
    [rla, rlo] = ll(G, v(10), v(11));  set(G.hRef, 'LatitudeData', rla, 'LongitudeData', rlo);
else
    set(G.hRef, 'LatitudeData', NaN, 'LongitudeData', NaN);
end
for k = 1:2
    if ~isnan(G.done(k)), set(G.hRing(k), 'Color', [0.20 0.90 0.30], 'LineWidth', 2.6);
    elseif G.dist(k) <= 5, set(G.hRing(k), 'Color', [1.00 1.00 0.20], 'LineWidth', 2.6);
    else, set(G.hRing(k), 'Color', [1.00 0.60 0.15], 'LineWidth', 1.6);
    end
end

i0 = find(tv >= t - G.win, 1);  if isempty(i0), i0 = 1; end
T = tv(i0:end);  E = D(i0:end, :);
wrap = @(a) cut(atan2(sin(a), cos(a))*180/pi);
set(G.hPsi,  'XData', T, 'YData', wrap(E(:, 4)));
set(G.hPsiC, 'XData', T, 'YData', wrap(E(:, 13)));
set(G.hU,  'XData', T, 'YData', E(:, 5));   set(G.hUC, 'XData', T, 'YData', E(:, 14));
set(G.hV,  'XData', T, 'YData', E(:, 6));   set(G.hVC, 'XData', T, 'YData', E(:, 15));
pm = E(:, 23) > 0.5;                              % 위치 지령은 위치 mode 에서만 의미가 있음
xc = E(:, 11);  yc = E(:, 12);  xc(~pm) = NaN;  yc(~pm) = NaN;
set(G.hX, 'XData', T, 'YData', E(:, 2));   set(G.hXC, 'XData', T, 'YData', xc);
set(G.hY, 'XData', T, 'YData', E(:, 3));   set(G.hYC, 'XData', T, 'YData', yc);
te = 20*ceil(max(t, 1)/20);  xl = [max(0, te - G.win), te];
if ~isequal(get(G.ax(1), 'XLim'), xl), set(G.ax, 'XLim', xl); end
pad_y(G.ax(2), E(:, [5 14]), 0.5);
pad_y(G.ax(3), E(:, [6 15]), 0.5);
pad_y(G.ax(4), E(:, 2:3), 20);

seg = round(v(15));  md = round(v(16));
nm = G.modeName{min(max(md, 0), 13) + 1};
if md == 9 || md == 10, nm = sprintf('%s (%s)', nm, G.color{min(max(round(v(17)), 1), 3)}); end
if md >= 3 && md <= 8 && v(18) > 0.5, nm = sprintf('%s (베이 %d)', nm, round(v(18))); end
% 11-30: 탐색은 카메라가 본 색·선회 방향·돈 각, 도킹은 지정 표식과 표 수
ex = '';
if md == 9 || md == 10
    cs = '아직 못 봄';  if v(23) > 0.5, cs = G.color{min(max(round(v(23)), 1), 3)}; end
    ds = '우현 선회(시계)';  if v(24) < 0, ds = '좌현 선회(반시계)'; end
    ex = sprintf('탐색: 카메라가 본 색 %s → %s,  돈 각 %.0f° / 360°', cs, ds, max(v(25), 0));
elseif md >= 2 && md <= 8
    js = 'OpenCV';  if bitget(G.flags, 1), js = 'VLM'; end
    ex = sprintf('도킹: 지정 표식 %s,  표 %d (10 이상이면 베이 결정),  판정 %s', G.dockTarget, round(v(26)), js);
end
set(G.txtMode, 'String', sprintf('구간 %d  %s  ·  %s', seg, G.segName{min(max(seg, 0), 7) + 1}, nm));
fb = bitand(uint16(v(19)), uint16([1 2 4 8 16 32]));
fn = {'GateRun','HoldWP1','Dock','Search','HoldWP2','Avoid'};
fl = strjoin(fn(fb > 0), ', ');  if isempty(fl), fl = '없음'; end
el = NaN;  if ~isnan(G.tStart), el = t - G.tStart; end
if ~isnan(G.tEnd), el = G.tEnd - G.tStart; end
hs = cell(1, 2);
for k = 1:2
    if ~isnan(G.done(k)), hs{k} = sprintf('WP%d 성공 (t = %.1f s)', k, G.done(k));
    else, hs{k} = sprintf('WP%d 거리 %.2f m, 정지 %.1f / 5 s', k, G.dist(k), G.hold(k));
    end
end
[lat, lon] = ll(G, v(1), v(2));
ln = { ...
    sprintf('경과 %.1f s  (출발선부터, 제한 900 s · B4 450 s)      접촉 %d 회      타임아웃 구간: %s', el, round(v(21)), fl), ...
    sprintf('위도 %.7f°  경도 %.7f°   북 %+7.2f  동 %+7.2f m', lat, lon, v(1), v(2)), ...
    sprintf('선수각 %+6.1f° (지령 %+6.1f°)   u %+5.2f (지령 %+5.2f)   v %+5.2f (지령 %+5.2f) m/s', ...
            v(3)*180/pi, v(12)*180/pi, v(4), v(13), v(5), v(14)), ...
    sprintf('추력  좌 %+5.0f  우 %+5.0f  선수 %+5.0f N', v(7), v(8), v(9)), ...
    [hs{1} '      ' hs{2}]};
if ~isempty(ex), ln = [{ex}, ln]; end
set(G.txt, 'String', ln);
end

function y = cut(y)
y([false; abs(diff(y)) > 180]) = NaN;            % +180 <-> -180 건너뛰는 자리에서 선을 끊음
end

% =====================================================================
function S = result(G)
S = struct('n', 0);
if isempty(G) || G.n == 0, return; end
D = G.D(1:G.n, :);
S.n = G.n;  S.t = D(:, 1);  S.D = D;
S.hold_done = G.done;  S.t_start = G.tStart;  S.t_end = G.tEnd;
end

function [lat, lon] = ll(G, x_n, y_n)
lat = G.lat0 + x_n*G.dLat;
lon = G.lon0 + y_n*G.dLon;
end

function [dLat, dLon] = deg_per_m(lat0)
a = 6378137.0;  f = 1/298.257223563;  e2 = f*(2 - f);
W = 1 - e2*sind(lat0)^2;  M = a*(1 - e2)/W^1.5;  N = a/sqrt(W);
dLat = rad2deg(1/M);  dLon = rad2deg(1/(N*cosd(lat0)));
end

function id = mic_id()
% base 변수 tp_mic (장치 이름 일부, 예 'AirPods') 가 있으면 그 입력 장치, 없으면 -1 (Windows 기본)
id = -1;  nm = base_or('tp_mic', '');
if isempty(nm), return, end
d = audiodevinfo;  k = find(contains({d.input.Name}, nm), 1);
if ~isempty(k), id = d.input(k).ID; end
end

function val = base_or(nm, def)
val = def;
try
    if evalin('base', sprintf('exist(''%s'',''var'')', nm)) == 1, val = evalin('base', nm); end
catch
end
end

function pad_y(ax, D, step)
lo = min(D(:));  hi = max(D(:));
if ~isfinite(lo) || ~isfinite(hi), return; end
yl = [step*floor((lo - 0.05*step)/step), step*ceil((hi + 0.05*step)/step)];
if yl(2) <= yl(1), yl(2) = yl(1) + step; end
if ~isequal(get(ax, 'YLim'), yl), set(ax, 'YLim', yl); end
end
