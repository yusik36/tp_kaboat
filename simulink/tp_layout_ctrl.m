function tp_layout_ctrl(ss)
%TP_LAYOUT_CTRL  Control 서브시스템 블록 배치 (12-14 선 정리)
%   build_mission 끝에서 부름. 블록 위치만 바꾸고 선은 다시 그림 (연결·동작은 그대로)
%
%   열 (왼쪽 -> 오른쪽): 입력 | ToNED·Outer·Residual·Heading | 오차 | PI·앞먹임 | 합 | ToBody | Alloc | 출력
%   From·상수·입력 포트는 받는 포트 바로 왼쪽, Goto 는 보내는 포트 바로 오른쪽 (다른 데도 가면 선 아래)

put(ss, 'ToNED',    [340 100 480 190]);
put(ss, 'Outer',    [340 260 500 810]);
put(ss, 'Residual', [340 900 500 1400]);
put(ss, 'Heading',  [340 1480 500 1880]);

oy = portY(ss, 'Outer', 'out');
atPort(ss, 'ErrXd', 'in', 1, oy(1), 640, 30);
atPort(ss, 'ErrYd', 'in', 1, oy(2), 640, 30);
atPort(ss, 'FF_N',  'in', 1, oy(3), 640, 50);
atPort(ss, 'FF_E',  'in', 1, oy(4), 640, 50);
ey = portY(ss, 'ErrXd', 'out');  atPort(ss, 'PI_xd', 'in', 1, ey(1), 740, 90);
ey = portY(ss, 'ErrYd', 'out');  atPort(ss, 'PI_yd', 'in', 1, ey(1), 740, 90);
py = portY(ss, 'PI_xd', 'out');  atPort(ss, 'AddN', 'in', 1, py(1), 1000, 30);
py = portY(ss, 'PI_yd', 'out');  atPort(ss, 'AddE', 'in', 1, py(1), 920, 30);
ay = portY(ss, 'AddN', 'out');
atPort(ss, 'ToBody', 'in', 1, ay(1), 1120, 140);
ty = portY(ss, 'ToBody', 'out');
alignTo(ss, ty, 'Alloc', 1:2, 1380, 160);
ly = portY(ss, 'Alloc', 'out');
outs = {'FL','FR','FB'};
for i = 1:3, atPort(ss, outs{i}, 'in', 1, ly(i), 1640, 30); end
% 기록용 CmdBody 는 오른쪽 위에 따로
put(ss, 'CmdBody', [860 60 980 150]);

% 태그·상수·입력 포트
B = find_system(ss, 'SearchDepth', 1, 'Type', 'Block');
for i = 1:numel(B)
    t = get_param(B{i}, 'BlockType');
    ph = get_param(B{i}, 'PortHandles');
    p0 = get_param(B{i}, 'Position');
    w = p0(3) - p0(1);  h = p0(4) - p0(2);
    if any(strcmp(t, {'From', 'Goto'})) || (strcmp(t, 'Constant') && ~strcmp(get_param(B{i}, 'Name'), 'Nmax'))
        set_param(B{i}, 'ShowName', 'off');      % 태그·상수는 글자가 블록 안에 보임
    end
    if strcmp(get_param(B{i}, 'Name'), 'Nmax'), w = 230; end
    if any(strcmp(t, {'From', 'Constant', 'Inport'}))
        ln = get_param(ph.Outport, 'Line');
        if ln == -1, continue; end
        d = get_param(ln, 'DstPortHandle');  d = d(d ~= -1);
        if isempty(d), continue; end
        p = get_param(d(1), 'Position');
        gap = 45;  if strcmp(t, 'Inport'), gap = 90; end
        if strcmp(t, 'From') || strcmp(t, 'Constant'), w = max(w, 70); h = 20; end
        set_param(B{i}, 'Position', round([p(1)-gap-w p(2)-h/2 p(1)-gap p(2)+h/2]));
    elseif strcmp(t, 'Goto')
        ln = get_param(ph.Inport, 'Line');
        if ln == -1, continue; end
        s = get_param(ln, 'SrcPortHandle');
        p = get_param(s, 'Position');
        n = numel(get_param(get_param(s, 'Line'), 'DstPortHandle'));
        if n <= 1
            set_param(B{i}, 'Position', round([p(1)+35 p(2)-9 p(1)+105 p(2)+9]));
        else
            set_param(B{i}, 'Position', round([p(1)+45 p(2)+8 p(1)+115 p(2)+26]));
        end
    end
end
Simulink.BlockDiagram.routeLine(find_system(ss, 'SearchDepth', 1, 'FindAll', 'on', 'Type', 'line'));
% 12-14 사용자 손 정리본 위치로 덮어씀 (표에 없는 새 블록만 위 규칙 배치로 남음)
if exist('tp_pos_ctrl', 'file'), tp_apply_pos(ss, tp_pos_ctrl(), tp_lines_ctrl()); end
end

function put(ss, name, p)
b = [ss '/' name];
if getSimulinkBlockHandle(b) > 0, set_param(b, 'Position', round(p)); end
end

function y = portY(ss, name, kind)
ph = get_param([ss '/' name], 'PortHandles');
if strcmp(kind, 'out'), h = ph.Outport; else, h = ph.Inport; end
y = arrayfun(@(k) get_param(h(k), 'Position') * [0; 1], 1:numel(h));
end

function atPort(ss, name, kind, k, y, x, w)
% 블록의 k 번째 포트가 높이 y 에 오도록 놓음 (크기는 그대로, 폭만 w)
b = [ss '/' name];
p = get_param(b, 'Position');  h = p(4) - p(2);
set_param(b, 'Position', round([x 0 x+w h]));
py = portY(ss, name, kind);
set_param(b, 'Position', round([x y-py(k) x+w y-py(k)+h]));
end

function alignTo(ss, sy, dst, di, x, w)
% dst 의 입력 di 가 높이 sy 에 오도록 높이·위치를 정함
b = [ss '/' dst];
h = 300;
for it = 1:3
    set_param(b, 'Position', round([x 0 x+w h]));
    dy = portY(ss, dst, 'in');  dy = dy(di);
    h = h * (sy(end) - sy(1)) / (dy(end) - dy(1));
end
set_param(b, 'Position', round([x 0 x+w h]));
dy = portY(ss, dst, 'in');
off = sy(1) - dy(di(1));
set_param(b, 'Position', round([x off x+w off+h]));
end
