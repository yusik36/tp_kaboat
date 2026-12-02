function M = tp_mission_order(file, dock_target, live)
%TP_MISSION_ORDER  출발 전 자연어 임무 지시(mission_order.txt)를 LLM 으로 읽어 지령으로 바꾼다 (가산 F1)
%
%   M = tp_mission_order('mission_order.txt', {'green','circle'}, llm_live)   % setup.m 이 부름
%   live = true 면 GCS 주행 중 지시를 위해 모델을 60 분 올려 둠, false 면 지시를 읽고 바로 내림
%   (12-02: 가제보 + MATLAB + 텍스트 LLM + VLM 이 겹쳐 PC 메모리가 모자랐음)
%
%   M.text         지시 원문 ('' = 파일이 없거나 비어 있음 -> setup.m 값 그대로)
%   M.dock_target  {색, 모양}  지시가 바꾸지 않은 칸은 들어온 dock_target 그대로
%   M.start_seg    지시가 정한 시작 구간 (-1 = 정하지 않음 -> setup.m 값 그대로)
%   M.cmd, M.info  tp_llm_command 의 결과 (GCS 가 표시)
%
%   파일 규칙: UTF-8, '%' 나 '#' 로 시작하는 줄은 주석, 나머지 줄을 이어 붙여 한 지시로 읽음
%   Ollama 가 떠 있지 않으면 2 s 안에 규칙 파서로 내려감. 떠 있으면 첫 호출(모델 적재)을 위해 120 s 까지 기다림
%   지시를 알아듣지 못하면(valid = false) 아무것도 바꾸지 않고 경고만 냄

if nargin < 3, live = false; end
ka = '0';  if live, ka = '60m'; end
M = struct('text', '', 'dock_target', {dock_target}, 'start_seg', -1, 'cmd', [], 'info', []);
up = false;
try
    webread('http://localhost:11434/api/version', weboptions('Timeout', 2));
    up = true;
catch
end
if up && live
    tp_llm_command('', 'warmup', true, 'keep_alive', ka);   % 지시가 없어도 모델을 올려 둠 -> GCS 주행 중 지시가 첫 호출 50 s 로 멈추지 않게
end

if ~isfile(file), return, end
L = readlines(file, 'Encoding', 'UTF-8');
L = strtrim(L);
L = L(L ~= "" & ~startsWith(L, "%") & ~startsWith(L, "#"));
if isempty(L), return, end
M.text = char(strjoin(L, ' '));
if up
    [M.cmd, M.info] = tp_llm_command(M.text, 'timeout', 120, 'keep_alive', ka);
else
    [M.cmd, M.info] = tp_llm_command(M.text, 'source', 'rule');
    M.info.err = 'Ollama 연결 안 됨 (localhost:11434)';
end

c = M.cmd;
if ~c.valid
    warning('tp:order', '임무 지시를 지령으로 바꾸지 못함 (%s): "%s" -> setup.m 값 그대로', M.info.source, M.text);
    return
end
if ~strcmp(c.dock_color, 'keep'), M.dock_target{1} = c.dock_color; end
if ~strcmp(c.dock_shape, 'keep'), M.dock_target{2} = c.dock_shape; end
M.start_seg = c.start_seg;
fprintf('임무 지시 (%s, %.2f s): "%s"\n  -> 도킹 표식 %s %s, 시작 구간 %s\n', M.info.source, M.info.latency, ...
    M.text, M.dock_target{:}, seg_name(M.start_seg));
end

function s = seg_name(k)
switch k
    case 0, s = '처음부터';
    case 2, s = 'HoldWP1(도킹)부터';
    case 5, s = 'HoldWP2(장애물)부터';
    otherwise, s = '그대로';
end
end
