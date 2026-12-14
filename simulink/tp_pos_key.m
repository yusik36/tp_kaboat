function k = tp_pos_key(b)
%TP_POS_KEY  배치 표에서 블록을 찾는 키
%   From 은 받는 포트('F>블록/포트'), Goto 는 보내는 포트('G<블록/포트'), 나머지는 블록 이름.
%   태그 블록은 빌드할 때마다 이름이 달라질 수 있어서 연결로 찾음
t = get_param(b, 'BlockType');
ph = get_param(b, 'PortHandles');
k = strrep(get_param(b, 'Name'), newline, ' ');
if strcmp(t, 'From')
    ln = get_param(ph.Outport, 'Line');
    if ln == -1, k = ''; return; end
    d = get_param(ln, 'DstPortHandle');  d = d(d ~= -1);
    if isempty(d), k = ''; return; end
    k = sprintf('F>%s/%d', strrep(get_param(get_param(d(1), 'Parent'), 'Name'), newline, ' '), get_param(d(1), 'PortNumber'));
elseif strcmp(t, 'Goto')
    ln = get_param(ph.Inport, 'Line');
    if ln == -1, k = ''; return; end
    s = get_param(ln, 'SrcPortHandle');
    k = sprintf('G<%s/%d', strrep(get_param(get_param(s, 'Parent'), 'Name'), newline, ' '), get_param(s, 'PortNumber'));
end
end
