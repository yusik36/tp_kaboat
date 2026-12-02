function [it, info] = tp_voice_intent(text, stt, varargin)
%TP_VOICE_INTENT  가산 F3: 받아 적은 음성 지령을 정지·재개·도킹 표식 변경·실패로 나눈다
%
%   [it, info] = tp_voice_intent('거기서 멈춰', struct('avg_logprob', -0.2, 'no_speech_prob', 0.01))
%
%   it.kind   'hold'   정지 -> 제자리 유지 (사용자 결정 12-02)
%             'resume' 재개 -> 하던 임무를 이어서
%             'target' 도킹 지정 표식 변경 (it.color, it.shape: 'red'.. / 'keep')
%             'fail'   못 알아들음 -> 안전 동작: 아무 지령도 바꾸지 않고 다시 말하라고 알림 (it.why)
%
%   순서 (안전 우선)
%     1) STT 신뢰도: 받아 적은 글이 없거나, 말이 없다고 보거나(no_speech_prob > 0.6), 글자 확률이 낮으면
%        (avg_logprob < -1.0) 실패. 값은 Whisper 기본값. 다만 Whisper 는 'no_speech 그리고 logprob' 로 보는데,
%        어휘 힌트(initial_prompt)를 주면 잡음만 있을 때 힌트를 되풀이하며 logprob 가 높게 나와 그 조건을 빠져나감
%        (12-02 개발 세트 A: 잡음 6 개 모두 "정지, 멈춰, 중단, 출발, 재개, 계속"). 그래서 no_speech 하나로 봄
%     2) 애매한 말: 정지와 재개가 함께 있거나, 색이나 모양이 둘 넘게 나오면 실패 (힌트 되풀이·잡음 섞인 받아쓰기)
%     3) 정지·재개는 키워드 규칙 (결정적이고 빠름. LLM 을 거치지 않음)
%     4) 그 밖은 표식 변경으로 보고 F1 해석기(LLM, 없으면 규칙)에 넘김. 거부되거나 시작 구간만 바꾸려 하면 실패
%     5) 근거 확인: 해석기가 고른 색·모양 낱말이 받아 적은 글에 없으면 실패 (세트 A 잡음 조건에서 "빨간"을 "알간"으로
%        받아 적자 LLM 이 초록을 지어낸 일. 슬롯 환각 막기)
%
%   옵션  'parser' 'llm'(기본) | 'rule'    'log' true
%         'gate' true(기본, 1·2 단계) | 'v1' (Whisper 기본 조건만, 12-02 처음 판) | false (1·2 단계를 끔)  -> 비교용

p = inputParser;
p.addParameter('parser', 'llm');
p.addParameter('gate', true);
p.addParameter('log', true);
p.parse(varargin{:});
o = p.Results;
if nargin < 2 || isempty(stt), stt = struct(); end
lp = getf(stt, 'avg_logprob', 0);  ns = getf(stt, 'no_speech_prob', 0);

it = struct('kind', 'fail', 'color', 'keep', 'shape', 'keep', 'why', '');
info = struct('text', char(text), 'avg_logprob', lp, 'no_speech_prob', ns, 'source', 'rule', 'latency', 0);
t = lower(strtrim(char(text)));
s = regexprep(t, '[\s\.,!?~·]', '');                 % 띄어쓰기·문장부호 없앤 것

% 1) STT 신뢰도
if isempty(s), it.why = '받아 적은 말 없음'; return, end
v1 = ischar(o.gate) && strcmp(o.gate, 'v1');     % 비교용: Whisper 기본 조건 그대로, 애매한 말 거르기 없음
if v1
    if ns > 0.6 && lp < -1.0, it.why = sprintf('말이 없다고 봄 (no_speech %.2f)', ns); return, end
    if lp < -1.0,             it.why = sprintf('인식 신뢰도 낮음 (logprob %.2f)', lp); return, end
elseif isequal(o.gate, true)
    if ns > 0.6,              it.why = sprintf('말이 없다고 봄 (no_speech %.2f)', ns); return, end
    if lp < -1.0,             it.why = sprintf('인식 신뢰도 낮음 (logprob %.2f)', lp); return, end
end

% 2) 정지·재개
stop_w = {'정지', '멈춰', '멈춤', '멈춥', '중단', '중지', '스톱', '스탑', 'stop', '기다려', '대기'};
go_w   = {'출발', '재개', '계속', '시작', '진행', '다시가', '가자', 'resume', 'go'};
isStop = any(cellfun(@(w) contains(s, w), stop_w));
isGo   = any(cellfun(@(w) contains(s, w), go_w));
nCol = any(contains(s, '빨')) + any(contains(s, {'초록', '녹색'})) + any(contains(s, {'파랑', '파란'})) ...
     + any(contains(s, {'노랑', '노란'})) + any(contains(s, '주황'));
nShp = any(contains(s, {'세모', '삼각'})) + any(contains(s, {'네모', '사각'})) + any(contains(s, {'동그라미', '원형'}));
if isequal(o.gate, true) && ((isStop && isGo) || nCol >= 2 || nShp >= 2)
    it.why = '애매한 말 (지령이 여럿 섞임)';  return
end
if isStop, it.kind = 'hold';   return, end
if isGo && ~has_target(s), it.kind = 'resume'; return, end

% 3) 표식 변경
tic;
if strcmp(o.parser, 'llm')
    [c, li] = tp_llm_command(t, 'log', o.log);
    info.source = li.source;
else
    c = tp_rule_parser(t);
end
info.latency = toc;
if ~c.valid, it.why = '임무 지령으로 바꿀 수 없는 말'; return, end
if strcmp(c.dock_color, 'keep') && strcmp(c.dock_shape, 'keep')
    it.why = '도킹 표식이 없음 (시작 구간은 출발 전 지시로만 바꿈)';  return
end
if isequal(o.gate, true)                         % 5) 근거 확인: LLM 이 고른 색·모양 낱말이 받아쓰기에 실제로 있어야 함
    syn = struct('red', {{'빨강', '빨간', '붉은', '적색', 'red'}}, 'green', {{'초록', '녹색', '그린', 'green'}}, ...
                 'blue', {{'파랑', '파란', '청색', '블루', 'blue'}}, 'yellow', {{'노랑', '노란', '황색', 'yellow'}}, ...
                 'orange', {{'주황', '오렌지', 'orange'}}, 'triangle', {{'삼각', '세모', 'triangle'}}, ...
                 'circle', {{'동그라미', '원', '써클', 'circle'}}, 'square', {{'사각', '네모', 'square'}});
    for v = {c.dock_color, c.dock_shape}
        if ~strcmp(v{1}, 'keep') && isfield(syn, v{1}) && ~any(contains(s, syn.(v{1})))
            it.why = sprintf('받아쓰기에 없는 %s 을(를) 해석기가 댐 (잘못 들었을 수 있음)', v{1});  return
        end
    end
end
it.kind = 'target';  it.color = c.dock_color;  it.shape = c.dock_shape;
end

function tf = has_target(s)
% "다시 출발해서 파란 네모로 가" 처럼 표식이 같이 있으면 표식 변경으로 봄
w = {'빨강', '빨간', '초록', '녹색', '파랑', '파란', '노랑', '노란', '주황', '세모', '삼각', '네모', '사각', '동그라미', '원'};
tf = any(cellfun(@(x) contains(s, x), w(1:end-1))) || ~isempty(regexp(s, '원(으로|베이|모양)', 'once'));
end

function v = getf(s, f, d)
v = d;
if isstruct(s) && isfield(s, f) && ~isempty(s.(f)), v = double(s.(f)); end
end
