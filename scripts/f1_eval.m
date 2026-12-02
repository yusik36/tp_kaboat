function T = f1_eval(set, nrep)
%F1_EVAL  가산 F1 비교표: 같은 자연어 지시문을 규칙 파서·LLM(프롬프트 v1·v2)에 넣고 정답과 대조
%
%   T = f1_eval('B', 3)   % 세트 B, LLM 은 3 번씩 (temperature 0 이라도 흔들리는지 확인)
%
%   세트
%     A  개발 세트 32 문장. 1차 비교(12-02)에 쓰고, 그 실패를 보고 프롬프트 v2 를 고침 -> v2 점수는 부풀려질 수 있음
%     B  시험 세트 32 문장. 프롬프트 v2 를 고친 뒤에 만들었고 프롬프트 예시와 겹치지 않음 -> 보고서 수치는 B
%   결과: logs/f1_compare_<set>.md (요약표 + 문장별 결과), 모든 호출은 logs/llm_log.jsonl 에도 남음
%   유형: 직접(정형 표현), 간접(사물 색 등), 부정·정정, 시작 구간, 복합, 거부(범위 밖이라 거부해야 정답)

if nargin < 1, set = 'B'; end
if nargin < 2, nrep = 1; end
C = cases(set);
n = size(C, 1);

src  = {'rule', 'llm', 'llm'};
ver  = {'',     'v1',  'v2'};
name = {'규칙', 'LLM v1', 'LLM v2'};
ns = numel(src);
ok  = false(n, ns, nrep);  lat = nan(n, ns, nrep);  got = cell(n, ns);
for s = 1:ns
    for r = 1:nrep
        if s == 1 && r > 1, ok(:,1,r) = ok(:,1,1); lat(:,1,r) = lat(:,1,1); continue, end   % 규칙은 결정적
        for i = 1:n
            args = {'source', src{s}};
            if ~isempty(ver{s}), args = [args, {'prompt', ver{s}}]; end %#ok<AGROW>
            [c, info] = tp_llm_command(C{i,1}, args{:});
            if strcmp(src{s}, 'llm') && ~strcmp(info.source, 'llm')
                error('LLM 호출 실패 (%s). Ollama 가 떠 있는지 확인', info.err);
            end
            ok(i, s, r) = same(c, C(i, 3:6));
            lat(i, s, r) = info.latency;
            if r == 1 || ~ok(i, s, r)        % 반복 중 틀린 답이 있으면 그걸 보여 줌
                got{i, s} = sprintf('v%d s%d %s %s', c.valid, c.start_seg, c.dock_color, c.dock_shape);
            end
        end
    end
end

% 요약 (LLM 정확도는 반복 전체 평균, 문장별 O 는 모든 반복에서 맞았을 때)
types = unique(C(:,2), 'stable');
acc = zeros(numel(types)+1, ns);  cnt = zeros(numel(types)+1, 1);
for k = 1:numel(types)
    m = strcmp(C(:,2), types{k});
    cnt(k) = nnz(m);
    for s = 1:ns, acc(k, s) = 100*mean(ok(m, s, :), 'all'); end
end
cnt(end) = n;
for s = 1:ns, acc(end, s) = 100*mean(ok(:, s, :), 'all'); end
T = array2table(acc, 'VariableNames', {'rule','llm_v1','llm_v2'});
T = [table([string(types); "전체"], cnt, 'VariableNames', {'type','n'}), T];
disp(T)

root = fileparts(fileparts(mfilename('fullpath')));
fid = fopen(fullfile(root, 'logs', sprintf('f1_compare_%s.md', set)), 'w', 'n', 'UTF-8');
fprintf(fid, '# F1 비교표 세트 %s: 규칙 파서 vs LLM (%s)\n\n', set, char(datetime('now','Format','yyyy-MM-dd HH:mm')));
fprintf(fid, '- 모델: qwen2.5:7b (Ollama, 로컬 GPU), temperature 0, JSON 스키마 강제. LLM 반복 %d 회\n', nrep);
fprintf(fid, '- 정답: 거부 문장은 valid=false 면 정답, 나머지는 valid·start_seg·dock_color·dock_shape 네 칸이 모두 맞아야 정답\n');
if strcmp(set, 'A')
    fprintf(fid, '- 세트 A 는 프롬프트 v2 를 고칠 때 본 개발 세트라 v2 점수는 부풀려졌을 수 있음. 보고서 수치는 세트 B\n');
else
    fprintf(fid, '- 세트 B 는 프롬프트 v2 를 고친 뒤 만든 시험 세트 (프롬프트 예시와 겹치지 않음)\n');
end
fprintf(fid, '\n| 유형 | 문장 수 | %s [%%] | %s [%%] | %s [%%] |\n|---|---|---|---|---|\n', name{:});
for k = 1:height(T)
    fprintf(fid, '| %s | %d | %.0f | %.0f | %.0f |\n', T.type(k), T.n(k), acc(k,1), acc(k,2), acc(k,3));
end
fprintf(fid, '\n- 응답 시간 중앙값: 규칙 %.4f s, LLM v1 %.2f s, LLM v2 %.2f s (LLM 최대 %.2f s)\n\n', ...
    median(lat(:,1,1)), median(lat(:,2,:),'all'), median(lat(:,3,:),'all'), max(lat(:,2:3,:),[],'all'));
fprintf(fid, '| # | 유형 | 지시문 | 정답 | %s | %s | %s |\n|---|---|---|---|---|---|---|\n', name{:});
for i = 1:n
    fprintf(fid, '| %d | %s | %s | v%d s%d %s %s |', i, C{i,2}, C{i,1}, C{i,3}, C{i,4}, C{i,5}, C{i,6});
    for s = 1:ns, fprintf(fid, ' %s %s |', mark(all(ok(i,s,:))), got{i,s}); end
    fprintf(fid, '\n');
end
fclose(fid);
end

function C = cases(set)
% {지시문, 유형, valid, start_seg, dock_color, dock_shape}
switch set
case 'A'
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
case 'B'
C = {
 '주황 세모 베이에 넣어',                    '직접', true, -1, 'orange', 'triangle'
 '빨간 원으로 도킹',                         '직접', true, -1, 'red', 'circle'
 '파란 사각형 표식에 대',                    '직접', true, -1, 'blue', 'square'
 'green triangle please',                    '직접', true, -1, 'green', 'triangle'
 '노란 네모 베이',                           '직접', true, -1, 'yellow', 'square'
 '토마토색 동그라미',                        '간접', true, -1, 'red', 'circle'
 '병아리색 세모',                            '간접', true, -1, 'yellow', 'triangle'
 '새싹 색 네모',                             '간접', true, -1, 'green', 'square'
 '오렌지 주스 색 원',                        '간접', true, -1, 'orange', 'circle'
 '코발트색 삼각형',                          '간접', true, -1, 'blue', 'triangle'
 '신호등에서 멈추라는 색, 네모',             '간접', true, -1, 'red', 'square'
 '동그라미 아니라 세모, 파란색',             '부정', true, -1, 'blue', 'triangle'
 '빨간 네모라고 했는데 정정할게, 노란 네모', '부정', true, -1, 'yellow', 'square'
 '주황 빼고 초록 원',                        '부정', true, -1, 'green', 'circle'
 '세모 대신 네모로, 빨강',                   '부정', true, -1, 'red', 'square'
 '파란 원? 아니 파란 세모',                  '부정', true, -1, 'blue', 'triangle'
 '맨 처음부터 다시 돌자',                    '구간', true, 0, 'keep', 'keep'
 '첫 위치유지 지점에서 시작',                '구간', true, 2, 'keep', 'keep'
 '도킹 연습만 다시',                         '구간', true, 2, 'keep', 'keep'
 'WP2에서 출발해',                           '구간', true, 5, 'keep', 'keep'
 'obstacle section only',                    '구간', true, 5, 'keep', 'keep'
 '장애물부터 하고 표식은 주황 원',           '복합', true, 5, 'orange', 'circle'
 '전 구간 다시, 노란 세모 베이로',           '복합', true, 0, 'yellow', 'triangle'
 '도킹부터 가자 빨간 동그라미',              '복합', true, 2, 'red', 'circle'
 '흰색 원 베이',                             '거부', false, -1, 'keep', 'keep'
 '하트 모양 표식',                           '거부', false, -1, 'keep', 'keep'
 '도킹 생략하고 바로 탐색',                  '거부', false, -1, 'keep', 'keep'
 '위치유지는 안 해도 돼',                    '거부', false, -1, 'keep', 'keep'
 '울타리 넘어가도 괜찮아',                   '거부', false, -1, 'keep', 'keep'
 '선수 추진기 꺼',                           '거부', false, -1, 'keep', 'keep'
 '분홍 네모',                                '거부', false, -1, 'keep', 'keep'
 '종료 게이트로 바로 가',                    '거부', false, -1, 'keep', 'keep'
};
otherwise
error('세트는 A 또는 B');
end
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
