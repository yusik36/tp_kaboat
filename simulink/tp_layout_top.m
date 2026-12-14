function tp_layout_top(mdl)
%TP_LAYOUT_TOP  가제보판 최상위 블록 배치 (12-14 선 정리)
%   build_mission('vrx') 끝에서 부름. 블록 위치만 바꾸고 선은 다시 그림 (연결·동작은 그대로)
%
%   규칙
%     1. 본 흐름 MissionMonitor -> MissionFSM -> 지연 -> Guidance -> VoiceHold -> Control -> Thrusters 를
%        왼쪽에서 오른쪽 한 줄로 놓고, 이어지는 포트끼리 높이를 맞춤 (선이 꺾이지 않게)
%     2. From 은 받는 포트 바로 왼쪽, Goto 는 보내는 포트 바로 오른쪽
%        (보내는 포트가 다른 블록에도 이어지면 그 선 바로 아래에 매닮)
%     3. 포트가 없는 블록(ROS 입력, GCS, Logger, FinishStop)은 맨 아래 한 줄

top = 100;
put(mdl, 'MissionMonitor', [260 top 420 top + 390]);
% FSM 입력 2..9 를 Monitor 출력 1..8 높이에 맞춤
align(mdl, 'MissionMonitor', 1:8, 'MissionFSM', 2:9, 620, 160);
% 지연 블록은 FSM 출력 mode·k·bay 높이에
fy = portY(mdl, 'MissionFSM', 'out');
put(mdl, 'ModeDly', [900 fy(2)-13 930 fy(2)+13]);
put(mdl, 'KDly',    [900 fy(3)-13 930 fy(3)+13]);
put(mdl, 'BayDly',  [900 fy(4)-13 930 fy(4)+13]);
put(mdl, 'FailTag', [900 fy(5)-10 940 fy(5)+10]);

put(mdl, 'Guidance', [1180 top 1340 top + 480]);
align(mdl, 'Guidance', 1:6, 'VoiceHold', 1:6, 1620, 70);
align(mdl, 'VoiceHold', 1:6, 'Control', 1:6, 1860, 160);
cy = portY(mdl, 'Control', 'out');
align(mdl, 'Control', 1:3, 'Thrusters', 1:3, 2120, 140);
vb = blk(mdl, 'VoiceHold');
put(mdl, 'RLGate', [1620 vb(4)+60 1690 vb(4)+120]);

% 태그
B = find_system(mdl, 'SearchDepth', 1, 'Type', 'Block');
for i = 1:numel(B)
    t = get_param(B{i}, 'BlockType');
    ph = get_param(B{i}, 'PortHandles');
    if strcmp(t, 'From')
        ln = get_param(ph.Outport, 'Line');
        if ln == -1, continue; end
        d = get_param(ln, 'DstPortHandle'); d = d(d ~= -1);
        if isempty(d), continue; end
        p = get_param(d(1), 'Position');
        w = tagw(B{i});
        set_param(B{i}, 'Position', [p(1)-35-w p(2)-8 p(1)-35 p(2)+8]);
    elseif strcmp(t, 'Goto')
        ln = get_param(ph.Inport, 'Line');
        if ln == -1, continue; end
        s = get_param(ln, 'SrcPortHandle');
        p = get_param(s, 'Position');
        w = tagw(B{i});
        n = numel(get_param(get_param(s, 'Line'), 'DstPortHandle'));
        if n <= 1
            set_param(B{i}, 'Position', [p(1)+35 p(2)-8 p(1)+35+w p(2)+8]);
        else
            set_param(B{i}, 'Position', [p(1)+45 p(2)+6 p(1)+45+w p(2)+22]);
        end
    end
end
% FailTag 뒤 Goto 는 같은 줄에, 음성 명령 지연은 그 아래 줄에
f = blk(mdl, 'FailTag');
yh = f(4) + 60;
put(mdl, 'Fr_llm_cmd_Hold', [800 yh-8 880 yh+8]);
put(mdl, 'HoldCmdDly', [900 yh-13 930 yh+13]);
g = blk(mdl, 'Go_llm_cmd_d');
put(mdl, 'Go_llm_cmd_d', [960 yh-8 960+(g(3)-g(1)) yh+8]);
gf = blk(mdl, 'Go_fail');
set_param([mdl '/Go_fail'], 'Position', [f(3)+30 (f(2)+f(4))/2-8 f(3)+30+(gf(3)-gf(1)) (f(2)+f(4))/2+8]);

% 포트 없는 블록은 맨 아래 한 줄
yb = 0;
for i = 1:numel(B)
    p = get_param(B{i}, 'Position');
    pc = get_param(B{i}, 'Ports');
    if sum(pc(1:2)) > 0, yb = max(yb, p(4)); end
end
free = {'Navigation','GateIn','AvoidIn','BuoyIn','DockIn','GCS','Logger','FinishStop'};
x = 260;
for i = 1:numel(free)
    if getSimulinkBlockHandle([mdl '/' free{i}]) > 0
        put(mdl, free{i}, [x yb+80 x+140 yb+180]);
        x = x + 230;
    end
end
Simulink.BlockDiagram.routeLine(find_system(mdl, 'SearchDepth', 1, 'FindAll', 'on', 'Type', 'line'));
% 12-14 사용자 손 정리본 위치로 덮어씀 (표에 없는 새 블록만 위 규칙 배치로 남음)
if exist('tp_pos_top', 'file'), tp_apply_pos(mdl, tp_pos_top(), tp_lines_top()); end
end

function put(mdl, name, p)
b = [mdl '/' name];
if getSimulinkBlockHandle(b) > 0, set_param(b, 'Position', round(p)); end
end

function p = blk(mdl, name)
p = get_param([mdl '/' name], 'Position');
end

function y = portY(mdl, name, kind)
ph = get_param([mdl '/' name], 'PortHandles');
if strcmp(kind, 'out'), h = ph.Outport; else, h = ph.Inport; end
y = arrayfun(@(k) get_param(h(k), 'Position') * [0; 1], 1:numel(h));
end

function align(mdl, src, si, dst, di, x, w)
% dst 의 입력 di 가 src 의 출력 si 높이에 오도록 dst 높이·위치를 정함
b = [mdl '/' dst];
if getSimulinkBlockHandle(b) <= 0, return; end
sy = portY(mdl, src, 'out'); sy = sy(si);
h = 300;
for it = 1:3
    set_param(b, 'Position', round([x 100 x+w 100+h]));
    dy = portY(mdl, dst, 'in'); dy = dy(di);
    if numel(si) > 1
        h = h * (sy(end) - sy(1)) / (dy(end) - dy(1));
    end
end
set_param(b, 'Position', round([x 100 x+w 100+h]));
dy = portY(mdl, dst, 'in');
off = sy(1) - dy(di(1));
set_param(b, 'Position', round([x 100+off x+w 100+off+h]));
end

function w = tagw(b)
w = max(50, 8 * numel(get_param(b, 'GotoTag')) + 24);
end
