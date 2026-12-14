function ch = add_mission_fsm(blk, pos)
%ADD_MISSION_FSM  임무 판단 Stateflow 차트(MissionFSM)를 blk 자리에 만든다
%
%   ch = add_mission_fsm('모델/경로/MissionFSM', [x1 y1 x2 y2])
%
%   2단 계층 차트
%     바깥 상자 = 임무 구간 (seg 0~7): Init, GateRun, HoldWP1, Dock, Search, HoldWP2, Avoid, Finish
%     안쪽 상자 = 세부 동작 (mode 0~13): Dock 안 여섯, Search 안 둘
%
%   입력 (포트 순서)
%     1 nav_ok    2 gate_cnt   3 at_pt     4 hold_ok   5 align_ok
%     6 bay_id    7 bay_conf   8 orbit_deg 9 fin_cross
%   출력
%     1 seg   2 mode   3 k (탐색 부표 1~3)   4 bay (결정한 베이 1~3)   5 fail (uint16 비트)
%   파라미터 (setup.m)
%     To_Gate To_Hold To_Dock To_SGo To_SOrb To_Avoid N_conf
%
%   전이 규칙
%     - 성공 전이가 1번, 타임아웃 전이가 2번 (번호가 작은 쪽을 먼저 검사)
%     - 플래그 조건은 W08 관례대로 '> 0.5'
%     - 타임아웃은 구간 단위. 넘기면 fail 비트를 세우고 다음 구간으로 감
%       (탐색만 부표마다 걸어서 한 색을 놓쳐도 다음 색으로 감)

if nargin < 2, pos = [300 100 520 320]; end
add_block('sflib/Chart', blk, 'Position', pos);
rt = sfroot;
ch = rt.find('-isa', 'Stateflow.Chart', 'Path', blk);
ch.ActionLanguage = 'MATLAB';
ch.ChartUpdate    = 'DISCRETE';
ch.SampleTime     = 'Ts_ctrl';

%% 데이터
ins = {'nav_ok','gate_cnt','at_pt','hold_ok','align_ok', ...
       'bay_id','bay_conf','orbit_deg','fin_cross'};
for i = 1:numel(ins)
    d = Stateflow.Data(ch);  d.Name = ins{i};  d.Scope = 'Input';  d.Port = i;
end
outs  = {'seg','mode','k','bay','fail'};
types = {'double','double','double','double','uint16'};
for i = 1:numel(outs)
    d = Stateflow.Data(ch);  d.Name = outs{i};  d.Scope = 'Output';  d.Port = i;
    d.DataType = types{i};
    d.Props.InitialValue = '0';
end
pars = {'To_Gate','To_Hold','To_Dock','To_SGo','To_SOrb','To_Avoid','N_conf','Start_seg'};
for i = 1:numel(pars)
    d = Stateflow.Data(ch);  d.Name = pars{i};  d.Scope = 'Parameter';
end

%% 바깥 상자 (위 줄: 왼쪽 → 오른쪽, 아래 줄: 오른쪽 → 왼쪽으로 ㄷ 자)
%   12-14: 간격을 넓히고 전이마다 나가는·들어오는 자리와 라벨 위치를 정함
%   (성공 전이는 위쪽, 타임아웃 전이는 아래쪽으로 돌려 라벨이 겹치지 않게). 조건·동작은 그대로
Init    = st(ch, 'Init',    ['Init' newline 'en: seg = 0; mode = 0;'],             [ 30 100 150  80]);
GateRun = st(ch, 'GateRun', ['GateRun' newline 'en: seg = 1; mode = 1;'],          [360 100 170  80]);
Hold1   = st(ch, 'HoldWP1', ['HoldWP1' newline 'en: seg = 2; mode = 2;'],          [700 100 170  80]);
Dock    = st(ch, 'Dock',    ['Dock' newline 'en: seg = 3;'],                       [1040 60 760 340]);
Search  = st(ch, 'Search',  ['Search' newline 'en: seg = 4; k = 1;'],              [1040 500 760 300]);
Hold2   = st(ch, 'HoldWP2', ['HoldWP2' newline 'en: seg = 5; mode = 11;'],         [700 600 170  80]);
Avoid   = st(ch, 'Avoid',   ['Avoid' newline 'en: seg = 6; mode = 12;'],           [360 600 170  80]);
Finish  = st(ch, 'Finish',  ['Finish' newline 'en: seg = 7; mode = 13;'],          [ 30 600 150  80]);

%% Dock 안쪽 (위 줄 → 오른쪽 끝에서 아래 줄로 내려와 왼쪽으로)
DSel  = st(Dock, 'DockSelect',   ['DockSelect' newline 'en: mode = 3;'],   [1080 150 170 70]);
DApp  = st(Dock, 'DockApproach', ['DockApproach' newline 'en: mode = 4;'], [1340 150 170 70]);
DAli  = st(Dock, 'DockAlign',    ['DockAlign' newline 'en: mode = 5;'],    [1600 150 170 70]);
DCrab = st(Dock, 'DockCrab',     ['DockCrab' newline 'en: mode = 6;'],     [1600 300 170 70]);
DHold = st(Dock, 'DockHold',     ['DockHold' newline 'en: mode = 7;'],     [1340 300 170 70]);
DExit = st(Dock, 'DockExit',     ['DockExit' newline 'en: mode = 8;'],     [1080 300 170 70]);

%% Search 안쪽
SGo  = st(Search, 'SearchGo',    ['SearchGo' newline 'en: mode = 9;'],     [1080 580 190 80]);
SOrb = st(Search, 'SearchOrbit', ['SearchOrbit' newline 'en: mode = 10;'], [1570 580 200 80]);
J = Stateflow.Junction(Search);
J.Position.Center = [1230 775];
J.Position.Radius = 8;

%% 기본 전이
tr(ch, [], Init, '', 1);
tr(Dock, [], DSel, '', 1);
tr(Search, [], SGo, '', 1);

%% 바깥 전이 (1 = 성공, 2 = 타임아웃). 뒤 세 칸: 나가는 시각, 들어오는 시각, 라벨 왼쪽 위
% 구간 단독 시험용 (setup.m 의 Start_seg). 채점 주행은 Start_seg = 0 이라 늘 GateRun 부터
tr(ch, Init,    Hold2,   '[nav_ok > 0.5 && Start_seg == 5]', 1, 5, 11, [230 400]);
tr(ch, Init,    Hold1,   '[nav_ok > 0.5 && Start_seg == 2]', 2, 12, 12, [330 40]);     % 도킹 단독 시험 (scripts/run_dock_only.m)
tr(ch, Init,    GateRun, '[nav_ok > 0.5]', 3, 3, 9, [205 98]);
tr(ch, GateRun, Hold1,   '[gate_cnt >= 6]', 1, 2, 10, [565 88]);
tr(ch, GateRun, Hold1,   ['[after(To_Gate, sec)]' newline '{fail = bitor(fail, uint16(1));}'], 2, 4, 8, [530 200]);
tr(ch, Hold1,   Dock,    '[hold_ok > 0.5]', 1, 2, 10, [895 88]);
tr(ch, Hold1,   Dock,    ['[after(To_Hold, sec)]' newline '{fail = bitor(fail, uint16(2));}'], 2, 4, 8, [760 250]);
tr(ch, Dock,    Search,  ['[after(To_Dock, sec)]' newline '{fail = bitor(fail, uint16(4));}'], 1, 6, 12, [1440 425]);
tr(ch, Hold2,   Avoid,   '[hold_ok > 0.5]', 1, 10, 2, [565 588]);
tr(ch, Hold2,   Avoid,   ['[after(To_Hold, sec)]' newline '{fail = bitor(fail, uint16(16));}'], 2, 8, 4, [470 700]);
tr(ch, Avoid,   Finish,  '[fin_cross > 0.5]', 1, 10, 2, [205 588]);
tr(ch, Avoid,   Finish,  ['[after(To_Avoid, sec)]' newline '{fail = bitor(fail, uint16(32));}'], 2, 8, 4, [120 700]);

%% Dock 안쪽 전이
tr(Dock, DSel,  DApp,   ['[bay_id > 0.5 && bay_conf >= N_conf]' newline '{bay = bay_id;}'], 1, 3, 9, [1200 105]);
tr(Dock, DApp,  DAli,   '[at_pt > 0.5]', 1, 3, 9, [1515 165]);
tr(Dock, DAli,  DCrab,  '[align_ok > 0.5]', 1, 6, 12, [1690 250]);
tr(Dock, DCrab, DHold,  '[at_pt > 0.5]', 1, 9, 3, [1515 312]);
tr(Dock, DHold, DExit,  '[hold_ok > 0.5]', 1, 9, 3, [1255 312]);
tr(ch,   DExit, Search, '[at_pt > 0.5]', 1, 6, 11, [1175 430]);

%% Search 안쪽 전이 (한 바퀴 돌거나 타임아웃이면 J. k < 3 이면 다음 부표, 아니면 HoldWP2)
tr(Search, SGo,  SOrb, '[at_pt > 0.5]', 1, 3, 9, [1360 595]);
tr(Search, SGo,  J,    ['[after(To_SGo, sec)]' newline '{fail = bitor(fail, uint16(8));}'], 2, 6, [], [1045 668]);
tr(Search, SOrb, J,    '[orbit_deg >= 360]', 1, 7, [], [1420 712]);
tr(Search, SOrb, J,    ['[after(To_SOrb, sec)]' newline '{fail = bitor(fail, uint16(8));}'], 2, 5, [], [1480 745]);
tr(Search, J,    SGo,  '[k < 3]{k = k + 1;}', 1, [], 4, [1262 705]);
tr(ch,     J,    Hold2, '', 2, [], 6, []);

an = Stateflow.Annotation(ch);
an.Text = ['seg = 바깥 상자(임무 구간), mode = 안쪽 동작' newline ...
           '전이 번호 1 = 성공, 2 = 타임아웃 (fail 비트를 세우고 다음 구간으로)'];
an.Position = [30 760 420 50];
end

function s = st(parent, name, label, p)
s = Stateflow.State(parent);
s.Name = name;
s.LabelString = label;
s.Position = p;
end

function t = tr(parent, src, dst, label, order, so, do, lab)
t = Stateflow.Transition(parent);
if ~isempty(src), t.Source = src; end
t.Destination = dst;
if isempty(src)
    p = dst.Position;
    t.SourceEndPoint = [p(1) + 30, p(2) - 20];
    t.MidPoint       = [p(1) + 30, p(2) - 10];
    t.DestinationOClock = 11;
end
if ~isempty(label), t.LabelString = label; end
if ~isempty(src), t.ExecutionOrder = order; end
if nargin >= 6 && ~isempty(so), t.SourceOClock = so; end
if nargin >= 7 && ~isempty(do), t.DestinationOClock = do; end
if nargin >= 8 && ~isempty(lab)
    lp = t.LabelPosition;  lp(1:2) = lab;  t.LabelPosition = lp;
end
end
