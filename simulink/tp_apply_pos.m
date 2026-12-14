function n = tp_apply_pos(sys, T, TL)
%TP_APPLY_POS  위치 표 T({키, 위치}) 를 sys 안 블록에 적용하고 선을 다시 그림
%   TL({선 키, Points}) 를 주면 선 꺾임점도 그대로 (tp_line_key 기준, 줄기 먼저 가지 나중)
%   키는 tp_pos_key 기준. 표에 없는 블록(새로 생긴 블록)은 규칙 배치 그대로 둠
B = find_system(sys, 'SearchDepth', 1, 'Type', 'Block');
B = B(~strcmp(B, sys));
n = 0;
for i = 1:numel(B)
    j = find(strcmp(T(:, 1), tp_pos_key(B{i})), 1);
    if isempty(j), continue; end
    set_param(B{i}, 'Position', T{j, 2});
    n = n + 1;
end
L = find_system(sys, 'SearchDepth', 1, 'FindAll', 'on', 'Type', 'line');
Simulink.BlockDiagram.routeLine(L);
if nargin < 3, return; end
for pass = 1:2                       % 1: 줄기, 2: 가지
    L = find_system(sys, 'SearchDepth', 1, 'FindAll', 'on', 'Type', 'line');
    for i = 1:numel(L)
        k = tp_line_key(L(i));
        if isempty(k) || (pass == 1) == startsWith(k, '~'), continue; end
        j = find(strcmp(TL(:, 1), k), 1);
        if isempty(j), continue; end
        try, set_param(L(i), 'Points', TL{j, 2}); catch, end
    end
end
end
