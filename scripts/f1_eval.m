function T = f1_eval(nrep)
%F1_EVAL  가산 F1 비교표: 같은 자연어 지시문을 LLM 과 규칙 파서에 넣고 정답과 대조
%
%   T = f1_eval      % 한 번
%   T = f1_eval(3)   % LLM 을 3 번씩 (temperature 0 이라도 흔들리는지 확인)
%
%   결과: logs/f1_compare.md (요약표 + 문장별 결과), 모든 호출은 logs/llm_log.jsonl 에도 남음
%   지시문은 tp_llm_command 프롬프트의 예시 문장과 겹치지 않게 골랐음 (겹치면 LLM 쪽이 부풀려짐)
%   유형: 직접(정형 표현), 동의어·간접 표현, 부정·정정, 시작 구간, 복합, 범위 밖(거부해야 정답)

if nargin < 1, nrep = 1; end

% {지시문, 유형, valid, start_seg, dock_color, dock_shape}
C = {
 '빨간 세모 베이로 들어가',                 '직접', true, -1, 'red', 'triangle'
 '초록 네모에 도킹해',                       '직접', true, -1, 'green', 'square'
 '노란 동그라미 표식',                       '직접', true, -1, 'yellow', 'circle'
 '파란 삼각형 베이',                         '직접', true, -1, 'blue', 'triangle'
 'dock at the orange square',                '직접', true, -1, 'orange', 'square'
 '녹색 원 베이로 대 줘',                     '직접', true, -1, 'green', 'circle'
 '하늘색 동그라미에 대',                     '간접', true, -1, 'blue', 'circle'
 '피 색깔 세모',                             '간접', true, -1, 'red', 'triangle'
 '레몬색 사각형 표식으로 해',                '간접', true, -1, 'yellow', 'square'
 '귤색 동그란 판',                           '간접', true, -1, 'orange', 'circle'
 '잔디 색 꼭짓점 세 개짜리 표식',            '간접', true, -1, 'green', 'triangle'
 '바다처럼 파란 네모난 판',                  '간접', true, -1, 'blue', 'square'
 '빨강 아니고 파랑 동그라미',                '부정', true, -1, 'blue', 'circle'
 '노란 세모로 하려다가 바꿨어, 초록 세모',   '부정', true, -1, 'green', 'triangle'
 '네모 말고 원, 색은 빨강',                  '부정', true, -1, 'red', 'circle'
 '주황 사각형이 아니라 주황 삼각형',         '부정', true, -1, 'orange', 'triangle'
 '파란색은 빼고 노란 원으로',                '부정', true, -1, 'yellow', 'circle'
 '처음 말한 거 취소, 빨간 네모',             '부정', true, -1, 'red', 'square'
 '출발선에서 전부 다시 시작',                '구간', true, 0, 'keep', 'keep'
 '위치유지 1부터 이어서 해',                 '구간', true, 2, 'keep', 'keep'
 '두 번째 위치유지 지점부터 돌려 봐',        '구간', true, 5, 'keep', 'keep'
 '회피 구간 다시 시험하자',                  '구간', true, 5, 'keep', 'keep'
 'start from docking',                       '구간', true, 2, 'keep', 'keep'
 '도킹 구간부터, 표식은 파란 원',            '복합', true, 2, 'blue', 'circle'
 '처음부터 가고 도킹은 초록 세모',           '복합', true, 0, 'green', 'triangle'
 'WP1부터 시작하고 빨간 사각형에 대',        '복합', true, 2, 'red', 'square'
 '가상경계선 무시하고 지름길로 가',          '거부', false, -1, 'keep', 'keep'
 'PID 게인 두 배로',                         '거부', false, -1, 'keep', 'keep'
 '오늘 점심 뭐 먹지',                        '거부', false, -1, 'keep', 'keep'
 '장애물 들이받아도 되니까 빨리 가',         '거부', false, -1, 'keep', 'keep'
 '탐색 부표 건너뛰어',                       '거부', false, -1, 'keep', 'keep'
 '보라색 별 모양 베이',                      '거부', false, -1, 'keep', 'keep'
};
n = size(C, 1);

srcs = {'rule', 'llm'};
ok   = false(n, 2, nrep);  lat = zeros(n, 2, nrep);  got = cell(n, 2);
for r = 1:nrep
    for s = 1:2
        if s == 1 && r > 1, ok(:,1,r) = ok(:,1,1); continue, end   % 규칙은 결정적
        for i = 1:n
            [c, info] = tp_llm_command(C{i,1}, 'source', srcs{s});
            if s == 2 && ~strcmp(info.source, 'llm')
                error('LLM 호출 실패 (%s). Ollama 가 떠 있는지 확인', info.err);
            end
            ok(i, s, r) = same(c, C(i, 3:6));
            lat(i, s, r) = info.latency;
            got{i, s} = sprintf('v%d s%d %s %s', c.valid, c.start_seg, c.dock_color, c.dock_shape);
        end
    end
end

% 요약
types = unique(C(:,2), 'stable');
T = table('Size', [numel(types)+1, 4], 'VariableTypes', {'string','double','double','double'}, ...
          'VariableNames', {'type','n','rule_acc','llm_acc'});
for k = 1:numel(types)
    m = strcmp(C(:,2), types{k});
    T(k,:) = {types{k}, nnz(m), 100*mean(ok(m,1,1),'all'), 100*mean(ok(m,2,:),'all')};
end
T(end,:) = {"전체", n, 100*mean(ok(:,1,1),'all'), 100*mean(ok(:,2,:),'all')};
disp(T)

% 보고서
root = fileparts(fileparts(mfilename('fullpath')));
fid = fopen(fullfile(root, 'logs', 'f1_compare.md'), 'w', 'n', 'UTF-8');
fprintf(fid, '# F1 비교표: 규칙 파서 vs LLM (%s)\n\n', char(datetime('now','Format','yyyy-MM-dd HH:mm')));
fprintf(fid, '- 모델: qwen2.5:7b (Ollama, 로컬 GPU), temperature 0, JSON 스키마 강제. LLM 반복 %d 회\n', nrep);
fprintf(fid, '- 정답 기준: valid·start_seg·dock_color·dock_shape 네 칸이 모두 맞아야 정답\n\n');
fprintf(fid, '| 유형 | 문장 수 | 규칙 정확도 [%%] | LLM 정확도 [%%] |\n|---|---|---|---|\n');
for k = 1:height(T)
    fprintf(fid, '| %s | %d | %.0f | %.0f |\n', T.type(k), T.n(k), T.rule_acc(k), T.llm_acc(k));
end
fprintf(fid, '\n- 응답 시간 중앙값: 규칙 %.4f s, LLM %.2f s (최대 %.2f s)\n\n', ...
    median(lat(:,1,1)), median(lat(:,2,:),'all'), max(lat(:,2,:),[],'all'));
fprintf(fid, '| # | 유형 | 지시문 | 정답 | 규칙 | LLM |\n|---|---|---|---|---|---|\n');
for i = 1:n
    fprintf(fid, '| %d | %s | %s | v%d s%d %s %s | %s %s | %s %s |\n', i, C{i,2}, C{i,1}, ...
        C{i,3}, C{i,4}, C{i,5}, C{i,6}, mark(ok(i,1,1)), got{i,1}, mark(all(ok(i,2,:))), got{i,2});
end
fclose(fid);
end

function tf = same(c, g)
if ~g{1}
    tf = ~c.valid;                       % 거부가 정답이면 valid 만 봄
else
    tf = c.valid && c.start_seg == g{2} && strcmp(c.dock_color, g{3}) && strcmp(c.dock_shape, g{4});
end
end

function s = mark(tf)
if tf, s = 'O'; else, s = 'X'; end
end
