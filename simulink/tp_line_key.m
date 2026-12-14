function k = tp_line_key(ln)
%TP_LINE_KEY  선 조각 키: 보내는 블록의 키/포트 '>' 이 조각이 닿는 받는 블록 키/포트들
%   블록 키는 tp_pos_key 기준이라 태그 블록 이름이 바뀌어도 같은 선을 찾음
s = get_param(ln, 'SrcPortHandle');
d = get_param(ln, 'DstPortHandle');  d = d(d ~= -1);
if s == -1 || isempty(d), k = ''; return; end
k = [pk(s) '>'];
c = arrayfun(@pk, d(:)', 'UniformOutput', false);
k = [k strjoin(sort(c), ',')];
% 가지 조각은 줄기와 구별
lp = get_param(ln, 'LineParent');
if ~isempty(lp) && lp ~= -1, k = ['~' k]; end
end

function s = pk(p)
s = sprintf('%s:%d', tp_pos_key(get_param(p, 'Parent')), get_param(p, 'PortNumber'));
end
