function cmd = tp_rule_parser(text)
%TP_RULE_PARSER  자연어 임무 지시를 키워드 규칙으로 지령 구조체로 바꾼다 (F1 비교 기준선)
%
%   cmd = tp_rule_parser('파란 네모 베이에 대고 도킹부터 시작해')
%
%   LLM(tp_llm_command)과 같은 꼴을 돌려줌. LLM 이 없거나 응답이 이상할 때 대체 경로로도 씀
%     cmd.valid      true = 임무 지령으로 읽음, false = 알아들을 수 없거나 범위 밖
%     cmd.start_seg  0 = 처음부터(채점 주행), 2 = HoldWP1 → 도킹부터, 5 = HoldWP2 → 장애물부터, -1 = 그대로
%     cmd.dock_color 'red' 'green' 'blue' 'yellow' 'orange' 또는 'keep'
%     cmd.dock_shape 'triangle' 'circle' 'square' 또는 'keep'
%
%   규칙: 단어가 문장에 있으면 그 값. 여러 개가 걸리면 처음 나온 것. 부정("말고", "아니고")은 모름

t = lower(string(text));

cmd = struct('valid', false, 'start_seg', -1, 'dock_color', 'keep', 'dock_shape', 'keep');

colors = {'red',    {'빨강', '빨간', '붉은', '적색', 'red'}
          'green',  {'초록', '녹색', '그린', 'green'}
          'blue',   {'파랑', '파란', '청색', '블루', 'blue'}
          'yellow', {'노랑', '노란', '황색', 'yellow'}
          'orange', {'주황', '오렌지', 'orange'}};
shapes = {'triangle', {'삼각', '세모', 'triangle'}
          'circle',   {'동그라미', '원형', '원 ', '써클', 'circle'}
          'square',   {'사각', '네모', 'square'}};
segs   = {0, {'처음부터', '전 구간', '전구간', '출발선', '게이트부터'}
          2, {'도킹부터', 'wp1부터', 'wp1 부터', '위치유지1', '첫 번째 위치유지'}
          5, {'wp2부터', 'wp2 부터', '장애물부터', '회피부터', '두 번째 위치유지'}};

cmd.dock_color = first_hit(t, colors, 'keep');
cmd.dock_shape = first_hit(t + " ", shapes, 'keep');   % '원 ' 이 문장 끝에서도 걸리게
cmd.start_seg  = first_hit(t, segs, -1);

cmd.valid = ~strcmp(cmd.dock_color, 'keep') || ~strcmp(cmd.dock_shape, 'keep') || cmd.start_seg >= 0;
end

function v = first_hit(t, table, dflt)
v = dflt;  best = inf;
for i = 1:size(table, 1)
    for w = table{i, 2}
        k = strfind(t, w{1});
        if ~isempty(k) && k(1) < best
            best = k(1);  v = table{i, 1};
        end
    end
end
end
