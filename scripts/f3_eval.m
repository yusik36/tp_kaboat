function T = f3_eval(set)
%F3_EVAL  가산 F3 음성 지령 비교표
%   f3_eval('A')  개발 세트: logs/f3_stt.csv   -> logs/f3_compare.md    (여기서 거르기 기준을 정함)
%   f3_eval('B')  검증 세트: logs/f3_stt_B.csv -> logs/f3_compare_B.md  (기준을 정한 뒤 한 번만 돌림)
%   받아쓰기는 tools/f3_voice_eval.py (WSL .venv-stt) 가 만듦
%
%   지표 (문장 40 개 = 20 문장 x 말 빠르기 2, snr0 조건에는 말 없는 잡음 6 개를 더함)
%     CER       받아 적은 글자 오류율 (띄어쓰기·문장부호 빼고, 말이 있는 클립만)
%     의도      정지·재개·표식 변경(색·모양까지)·거부를 맞힌 비율. 거부 문장과 잡음은 'fail' 이 정답
%     오동작    정답과 다른 지령을 실제로 실행한 비율 (fail 로 멈춘 것은 오동작 아님) -> 안전 지표
%     놓침      실행했어야 할 지령을 fail 로 버린 비율 (다시 말하면 됨)
%   비교: STT 모델 base/small, 어휘 힌트 없음/있음, 거르기 v1(Whisper 기본)/v2(no_speech 단독 + 애매한 말)/끔,
%         해석 규칙/LLM

if nargin < 1, set = 'A'; end
root = fileparts(fileparts(mfilename('fullpath')));
sfx = '';  if strcmp(set, 'B'), sfx = '_B'; end
S = readtable(fullfile(root, 'logs', ['f3_stt' sfx '.csv']), 'TextType', 'string', 'Delimiter', ',', 'Encoding', 'UTF-8');
setf = 'f3_voice_set.csv';  if strcmp(set, 'B'), setf = 'f3_voice_set_B.csv'; end
R = readtable(fullfile(root, 'tools', setf), 'TextType', 'string', 'Encoding', 'UTF-8');
R.color(ismissing(R.color)) = "";  R.shape(ismissing(R.shape)) = "";  S.text(ismissing(S.text)) = "";
truth = containers.Map();
for i = 1:height(R)
    truth(char(R.id(i))) = struct('text', char(R.text(i)), 'intent', char(R.intent(i)), ...
                                  'color', char(R.color(i)), 'shape', char(R.shape(i)));
end
cache = containers.Map();                                % 같은 글은 LLM 을 한 번만 부름

cfg = {};
for mdl = ["base" "small"]
    for h = ["none" "hint"]
        cfg(end+1, :) = {char(mdl), char(h), 'llm', 'v1'}; %#ok<AGROW>
        cfg(end+1, :) = {char(mdl), char(h), 'llm', 'v2'}; %#ok<AGROW>
    end
end
cfg(end+1, :) = {'small', 'hint', 'rule', 'v2'};
cfg(end+1, :) = {'small', 'hint', 'llm', 'off'};
cfg = cfg(ismember(string(cfg(:,1)) + string(cfg(:,2)), unique(S.model + S.hint)), :);
conds = ["clean","snr20","snr10","snr0"];
T = table();  W = {};
for c = 1:size(cfg, 1)
    gate = cfg{c,4};  if strcmp(gate, 'v2'), gate = true; elseif strcmp(gate, 'off'), gate = false; end
    for k = 1:numel(conds)
        m = S.model == cfg{c,1} & S.hint == cfg{c,2} & S.cond == conds(k);
        if k == 4, m = m | (S.model == cfg{c,1} & S.hint == cfg{c,2} & S.cond == "noise"); end
        rows = S(m, :);
        if isempty(rows), continue, end
        n = height(rows);  ok = 0;  bad = 0;  miss = 0;  cer = [];
        for i = 1:n
            id = char(rows.id(i));
            if startsWith(id, 'n')
                g = struct('text', '(잡음)', 'intent', 'reject', 'color', '', 'shape', '');
            else
                g = truth(id);
                cer(end+1) = edit_cer(g.text, char(rows.text(i))); %#ok<AGROW>
            end
            stt = struct('avg_logprob', rows.avg_logprob(i), 'no_speech_prob', rows.no_speech_prob(i));
            key = sprintf('%s|%s|%s|%s', cfg{c,3}, char(rows.text(i)), cfg{c,4}, mat2str([stt.avg_logprob stt.no_speech_prob]));
            if isKey(cache, key), it = cache(key);
            else, it = tp_voice_intent(rows.text(i), stt, 'parser', cfg{c,3}, 'gate', gate, 'log', false); cache(key) = it;
            end
            want = g.intent;  if strcmp(want, 'reject'), want = 'fail'; end
            right = strcmp(it.kind, want);
            if right && strcmp(want, 'target')
                right = strcmp(it.color, g.color) && strcmp(it.shape, g.shape);
            end
            ok = ok + right;
            wrong = ~right && ~strcmp(it.kind, 'fail');
            bad = bad + wrong;
            if ~right && strcmp(it.kind, 'fail') && ~strcmp(want, 'fail'), miss = miss + 1; end
            if wrong && strcmp(cfg{c,1}, 'small') && strcmp(cfg{c,2}, 'hint') && strcmp(cfg{c,3}, 'llm') && strcmp(cfg{c,4}, 'v2')
                W(end+1, :) = {char(conds(k)), id, g.text, char(rows.text(i)), ...
                               sprintf('%s %s %s', it.kind, it.color, it.shape)}; %#ok<AGROW>
            end
        end
        T = [T; table(string(cfg{c,1}), string(cfg{c,2}), string(cfg{c,3}), string(cfg{c,4}), conds(k), n, ...
                     100*mean(cer), 100*ok/n, 100*bad/n, 100*miss/n, mean(rows.dt), ...
                     'VariableNames', {'model','hint','parser','gate','cond','n','CER','intent','wrong','miss','stt_s'})]; %#ok<AGROW>
    end
end
write_md(T, W, set, fullfile(root, 'logs', ['f3_compare' sfx '.md']));
end

function e = edit_cer(ref, hyp)
a = regexprep(ref, '[\s\.,!?~]', '');  b = regexprep(hyp, '[\s\.,!?~]', '');
D = zeros(numel(a)+1, numel(b)+1);  D(:,1) = 0:numel(a);  D(1,:) = 0:numel(b);
for i = 1:numel(a)
    for j = 1:numel(b)
        D(i+1,j+1) = min([D(i,j+1)+1, D(i+1,j)+1, D(i,j) + (a(i) ~= b(j))]);
    end
end
e = D(end, end) / max(numel(a), 1);
end

function write_md(T, W, set, f)
fid = fopen(f, 'w', 'n', 'UTF-8');
if strcmp(set, 'B')
    fprintf(fid, '# 가산 F3 음성 지령 비교: 검증 세트 B (%s)\n\n', datestr(now, 'yyyy-mm-dd HH:MM'));
    fprintf(fid, '세트 A 로 거르기 기준(v2)을 정한 뒤 처음 보는 문장으로 한 번만 돌림. `tools/f3_voice_set_B.csv` 20 문장 x 말 빠르기 2. 잡음 난수도 A 와 다름.\n\n');
else
    fprintf(fid, '# 가산 F3 음성 지령 비교: 개발 세트 A (%s)\n\n', datestr(now, 'yyyy-mm-dd HH:MM'));
    fprintf(fid, '`tools/f3_voice_set.csv` 20 문장(정지 5, 재개 4, 표식 변경 7, 거부 4) x 말 빠르기 2 = 40 클립, Windows TTS(Heami)로 합성. 이 세트를 보고 거르기 v1 -> v2 로 바꿈.\n\n');
end
fprintf(fid, '- snr0 줄에는 말 없는 배 잡음 6 개를 더함(아무 지령도 나오면 안 됨). 잡음은 갈색 잡음 + 엔진 80/160 Hz + 파도처럼 바뀌는 세기\n');
fprintf(fid, '- 의도: 맞힌 비율. **오동작: 정답과 다른 지령을 실행한 비율(안전 지표, 0 이 목표)**. 놓침: 실행했어야 할 지령을 버린 비율(다시 말하면 됨)\n');
fprintf(fid, '- 실패 시 안전 동작: 아무 지령도 바꾸지 않고 GCS 에 다시 말하라고 표시. 정지·재개는 규칙, 표식 변경은 F1 LLM 해석기\n');
fprintf(fid, '- 거르기 v1: Whisper 기본(no_speech>0.6 그리고 logprob<-1, 또는 logprob<-1). v2: no_speech>0.6 단독 + logprob<-1 + 애매한 말(정지·재개 동시, 색·모양 둘 이상) 거부\n\n');
fprintf(fid, '| STT | 어휘 힌트 | 해석 | 거르기 | 조건 | n | CER %% | 의도 %% | 오동작 %% | 놓침 %% | STT s |\n|---|---|---|---|---|---|---|---|---|---|---|\n');
for i = 1:height(T)
    fprintf(fid, '| %s | %s | %s | %s | %s | %d | %.1f | %.0f | %.0f | %.0f | %.2f |\n', T.model(i), T.hint(i), ...
            upper(T.parser(i)), T.gate(i), T.cond(i), T.n(i), T.CER(i), T.intent(i), T.wrong(i), T.miss(i), T.stt_s(i));
end
fprintf(fid, '\n## 주행 설정(small + 힌트 + LLM + 거르기 v2)의 오동작 전부\n\n| 조건 | 클립 | 정답 | 받아쓰기 | 실행한 것 |\n|---|---|---|---|---|\n');
for i = 1:size(W, 1)
    fprintf(fid, '| %s | %s | %s | %s | %s |\n', W{i,:});
end
if isempty(W), fprintf(fid, '| - | - | - | - | 없음 |\n'); end
fclose(fid);
fprintf('-> %s\n', f);
end
