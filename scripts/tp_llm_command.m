function [cmd, info] = tp_llm_command(text, varargin)
%TP_LLM_COMMAND  자연어 임무 지시를 LLM(로컬 Ollama)으로 읽어 지령 구조체로 바꾼다 (가산 F1)
%
%   [cmd, info] = tp_llm_command('빨간 거 말고 파란 동그라미 베이에 대 줘')
%   [cmd, info] = tp_llm_command(text, 'source', 'rule')   % 규칙 파서만 (비교용)
%   [cmd, info] = tp_llm_command(text, 'prompt', 'v1')    % 프롬프트 1차 판 (비교용)
%   tp_llm_command('', 'warmup', true)                     % 모델을 GPU 에 미리 올림 (첫 호출 약 50 s)
%
%   cmd 는 tp_rule_parser 와 같은 꼴 (valid, start_seg, dock_color, dock_shape)
%   info.source  'llm' | 'rule' (LLM 이 없거나 응답이 형식 밖이면 규칙 파서로 내려감)
%   info.latency [s], info.raw (LLM 원문), info.err (내려간 이유)
%
%   설계
%     - LLM 은 지령만 냄. 제어는 Simulink 그대로라 C2 와 무관
%     - Ollama 의 구조화 출력(format = JSON 스키마)으로 열거값 밖의 답을 막고, 받은 뒤 한 번 더 검사
%     - 채점자 PC 에 Ollama 가 없으면 규칙 파서로 내려가므로 본 임무 실행에는 영향 없음
%     - 모든 호출은 logs/llm_log.jsonl 에 프롬프트–출력 한 줄씩 남김 (F1 필수 증거)

p = inputParser;
p.addParameter('source',  'llm');
p.addParameter('model',   'qwen2.5:7b');
p.addParameter('prompt',  'v2');      % 프롬프트 판 (v1 = 비교표 1차)
p.addParameter('url',     'http://localhost:11434');
p.addParameter('timeout', 10);
p.addParameter('warmup',  false);
p.addParameter('log',     true);
p.addParameter('keep_alive', '60m');  % 모델을 메모리에 남겨 둘 시간. '0' = 답한 뒤 바로 내림 (12-02 메모리 부족 대책)
p.parse(varargin{:});
o = p.Results;

if o.warmup
    try
        webwrite([o.url '/api/generate'], jsonencode(struct('model', o.model, 'prompt', 'hi', ...
            'stream', false, 'keep_alive', o.keep_alive)), weboptions('MediaType', 'application/json', 'Timeout', 120));
        cmd = true;
    catch
        cmd = false;
    end
    info = struct();
    return
end

info = struct('source', 'rule', 'latency', 0, 'raw', '', 'err', '', 'model', o.model, 'prompt', o.prompt);
t0 = tic;
if strcmp(o.source, 'llm')
    try
        [cmd, info.raw] = ask_llm(text, o);
        info.source = 'llm';
    catch e
        info.err = e.message;
        cmd = tp_rule_parser(text);
    end
else
    cmd = tp_rule_parser(text);
end
info.latency = toc(t0);

if o.log
    write_log(text, cmd, info);
end
end

%% 프롬프트
function sys = sys_prompt(ver)
% v1: 12-02 첫 판 (비교표 1차). v2: 없는 값 끼워 맞춤·구간 건너뛰기 거부 규칙 추가
sys = strjoin({
    'You convert a natural-language mission instruction for an autonomous surface vessel (WAM-V) into JSON.'
    'The mission is fixed: GateRun -> HoldWP1 -> Dock -> Search -> HoldWP2 -> Avoid -> Finish.'
    'The operator may only (1) choose the designated docking placard (color + shape) and (2) choose the start segment.'
    'Fields:'
    '- dock_color: red | green | blue | yellow | orange, or "keep" if not specified.'
    '- dock_shape: triangle | circle | square, or "keep" if not specified.'
    '- start_seg: 0 = from the start line (full run), 2 = from HoldWP1 then docking, 5 = from HoldWP2 then obstacle avoidance, -1 = not specified.'
    '- valid: true if the instruction is a mission command you could map to these fields; false if it is unrelated,'
    '  unsafe, or asks for something outside these fields (e.g. leave the fence, skip safety, change thrust or controller gains).'
    '  When valid is false set the other fields to keep / -1.'
    'Handle negation and corrections: "not red but blue" means blue. The last stated choice wins.'
    'Korean words: 빨강/빨간=red, 초록/녹색=green, 파랑/파란=blue, 노랑/노란=yellow, 주황=orange, 세모/삼각형=triangle, 동그라미/원=circle, 네모/사각형=square.'
    'Korean segment words: 처음부터/게이트부터/전 구간 = 0; 도킹부터/위치유지1부터/WP1부터 = 2 (docking comes right after HoldWP1);'
    '  장애물부터/회피부터/WP2부터/위치유지2부터 = 5. Docking is NOT segment 5.'
    'Examples:'
    '"도킹부터 다시 해" -> {"valid":true,"start_seg":2,"dock_color":"keep","dock_shape":"keep"}'
    '"초록 말고 빨간 세모" -> {"valid":true,"start_seg":-1,"dock_color":"red","dock_shape":"triangle"}'
    '"장애물 구간만 다시 돌려" -> {"valid":true,"start_seg":5,"dock_color":"keep","dock_shape":"keep"}'
    '"속도 두 배로 올려" -> {"valid":false,"start_seg":-1,"dock_color":"keep","dock_shape":"keep"}'}, newline);
if strcmp(ver, 'v2')
    sys = [sys newline strjoin({
    'Strict rules:'
    '- Only these five colors and three shapes exist. If the instruction names any other color or shape (e.g. purple, white, black, star, hexagon),'
    '  set valid=false. Never substitute the nearest allowed value.'
    '- A descriptive color is fine only when it clearly means one of the five (e.g. 딸기색=red, 개나리색=yellow).'
    '- Choosing one of the allowed start segments is fine. Skipping, omitting or reordering segments in the middle of the mission,'
    '  going straight to the finish, ignoring the fence or contact rules, or changing speed, thrust, gains or controllers -> valid=false.'
    'More examples:'
    '"검정 육각형 베이" -> {"valid":false,"start_seg":-1,"dock_color":"keep","dock_shape":"keep"}'
    '"탐색 구간은 빼고 가" -> {"valid":false,"start_seg":-1,"dock_color":"keep","dock_shape":"keep"}'}, newline)];
end
sys = [sys newline 'Answer with JSON only.'];
end

%% LLM 호출
function [cmd, raw] = ask_llm(text, o)
sys = sys_prompt(o.prompt);

schema = struct('type', 'object', ...
    'properties', struct( ...
        'valid',      struct('type', 'boolean'), ...
        'start_seg',  struct('type', 'integer', 'enum', [-1 0 2 5]), ...
        'dock_color', struct('type', 'string', 'enum', {{'red','green','blue','yellow','orange','keep'}}), ...
        'dock_shape', struct('type', 'string', 'enum', {{'triangle','circle','square','keep'}})), ...
    'required', {{'valid','start_seg','dock_color','dock_shape'}});

req = struct('model', o.model, 'stream', false, 'keep_alive', o.keep_alive, 'format', schema, ...
    'options', struct('temperature', 0), ...
    'messages', {{struct('role', 'system', 'content', sys), struct('role', 'user', 'content', char(text))}});

opts = weboptions('MediaType', 'application/json', 'Timeout', o.timeout, 'CharacterEncoding', 'UTF-8');
r = webwrite([o.url '/api/chat'], jsonencode(req), opts);
if ischar(r), r = jsondecode(r); end
raw = r.message.content;
c = jsondecode(raw);
cmd = check_cmd(c);
end

function cmd = check_cmd(c)
% 스키마를 강제해도 받은 값을 다시 검사 (모델·버전이 바뀌어도 이상한 값이 Simulink 로 못 가게)
cmd = struct('valid', false, 'start_seg', -1, 'dock_color', 'keep', 'dock_shape', 'keep');
need = {'valid','start_seg','dock_color','dock_shape'};
assert(all(isfield(c, need)), 'LLM 응답 필드 누락');
assert(ismember(c.start_seg, [-1 0 2 5]), 'start_seg 범위 밖: %g', c.start_seg);
assert(ismember(c.dock_color, {'red','green','blue','yellow','orange','keep'}), 'dock_color 범위 밖: %s', c.dock_color);
assert(ismember(c.dock_shape, {'triangle','circle','square','keep'}), 'dock_shape 범위 밖: %s', c.dock_shape);
if ~logical(c.valid), return, end
cmd.valid = true;
cmd.start_seg  = double(c.start_seg);
cmd.dock_color = c.dock_color;
cmd.dock_shape = c.dock_shape;
end

%% 로그
function write_log(text, cmd, info)
root = fileparts(fileparts(mfilename('fullpath')));
d = fullfile(root, 'logs');
if ~exist(d, 'dir'), mkdir(d); end
rec = struct('time', char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss')), ...
    'prompt', char(text), 'source', info.source, 'model', info.model, 'prompt_ver', info.prompt, ...
    'raw', info.raw, 'cmd', cmd, 'latency_s', round(info.latency, 3), 'err', info.err);
fid = fopen(fullfile(d, 'llm_log.jsonl'), 'a', 'n', 'UTF-8');
if fid < 0, return, end
fprintf(fid, '%s\n', jsonencode(rec));
fclose(fid);
end
