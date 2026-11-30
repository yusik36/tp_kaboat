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
Init    = st(ch, 'Init',    ['Init' newline 'en: seg = 0; mode = 0;'],             [ 30  60 150  80]);
GateRun = st(ch, 'GateRun', ['GateRun' newline 'en: seg = 1; mode = 1;'],          [230  60 170  80]);
Hold1   = st(ch, 'HoldWP1', ['HoldWP1' newline 'en: seg = 2; mode = 2;'],          [460  60 170  80]);
Dock    = st(ch, 'Dock',    ['Dock' newline 'en: seg = 3;'],                       [700  20 640 330]);
Search  = st(ch, 'Search',  ['Search' newline 'en: seg = 4; k = 1;'],              [700 420 640 270]);
Hold2   = st(ch, 'HoldWP2', ['HoldWP2' newline 'en: seg = 5; mode = 11;'],         [460 500 170  80]);
Avoid   = st(ch, 'Avoid',   ['Avoid' newline 'en: seg = 6; mode = 12;'],           [230 500 170  80]);
Finish  = st(ch, 'Finish',  ['Finish' newline 'en: seg = 7; mode = 13;'],          [ 30 500 150  80]);

%% Dock 안쪽 (위 줄 → 오른쪽 끝에서 아래 줄로 내려와 왼쪽으로)
DSel  = st(Dock, 'DockSelect',   ['DockSelect' newline 'en: mode = 3;'],   [730  90 170 70]);
DApp  = st(Dock, 'DockApproach', ['DockApproach' newline 'en: mode = 4;'], [940  90 170 70]);
DAli  = st(Dock, 'DockAlign',    ['DockAlign' newline 'en: mode = 5;'],    [1150 90 170 70]);
DCrab = st(Dock, 'DockCrab',     ['DockCrab' newline 'en: mode = 6;'],     [1150 240 170 70]);
DHold = st(Dock, 'DockHold',     ['DockHold' newline 'en: mode = 7;'],     [940  240 170 70]);
DExit = st(Dock, 'DockExit',     ['DockExit' newline 'en: mode = 8;'],     [730  240 170 70]);

%% Search 안쪽
SGo  = st(Search, 'SearchGo',    ['SearchGo' newline 'en: mode = 9;'],     [740  490 190 80]);
SOrb = st(Search, 'SearchOrbit', ['SearchOrbit' newline 'en: mode = 10;'], [1100 490 200 80]);
J = Stateflow.Junction(Search);
J.Position.Center = [1020 640];
J.Position.Radius = 8;

%% 기본 전이
tr(ch, [], Init, '', 1);
tr(Dock, [], DSel, '', 1);
tr(Search, [], SGo, '', 1);

%% 바깥 전이 (1 = 성공, 2 = 타임아웃)
% 구간 단독 시험용 (setup.m 의 Start_seg). 채점 주행은 Start_seg = 0 이라 늘 GateRun 부터
tr(ch, Init,    Hold2,   '[nav_ok > 0.5 && Start_seg == 5]', 1);
tr(ch, Init,    Hold1,   '[nav_ok > 0.5 && Start_seg == 2]', 2);     % 도킹 단독 시험 (scripts/run_dock_only.m)
tr(ch, Init,    GateRun, '[nav_ok > 0.5]', 3);
tr(ch, GateRun, Hold1,   '[gate_cnt >= 6]', 1);
tr(ch, GateRun, Hold1,   '[after(To_Gate, sec)]{fail = bitor(fail, uint16(1));}', 2);
tr(ch, Hold1,   Dock,    '[hold_ok > 0.5]', 1);
tr(ch, Hold1,   Dock,    '[after(To_Hold, sec)]{fail = bitor(fail, uint16(2));}', 2);
tr(ch, Dock,    Search,  '[after(To_Dock, sec)]{fail = bitor(fail, uint16(4));}', 1);
tr(ch, Hold2,   Avoid,   '[hold_ok > 0.5]', 1);
tr(ch, Hold2,   Avoid,   '[after(To_Hold, sec)]{fail = bitor(fail, uint16(16));}', 2);
tr(ch, Avoid,   Finish,  '[fin_cross > 0.5]', 1);
tr(ch, Avoid,   Finish,  '[after(To_Avoid, sec)]{fail = bitor(fail, uint16(32));}', 2);

%% Dock 안 전이. 마지막 DockExit 에서 바깥 Search 로 바로 나감
tr(Dock, DSel,  DApp,   '[bay_id > 0.5 && bay_conf >= N_conf]{bay = bay_id;}', 1);
tr(Dock, DApp,  DAli,   '[at_pt > 0.5]', 1);
tr(Dock, DAli,  DCrab,  '[align_ok > 0.5]', 1);
tr(Dock, DCrab, DHold,  '[at_pt > 0.5]', 1);
tr(Dock, DHold, DExit,  '[hold_ok > 0.5]', 1);
tr(ch,   DExit, Search, '[at_pt > 0.5]', 1);

%% Search 안 전이. 성공·타임아웃 모두 접점 J 로 모아 다음 부표 또는 HoldWP2 로
tr(Search, SGo,  SOrb, '[at_pt > 0.5]', 1);
tr(Search, SGo,  J,    '[after(To_SGo, sec)]{fail = bitor(fail, uint16(8));}', 2);
tr(Search, SOrb, J,    '[orbit_deg >= 360]', 1);
tr(Search, SOrb, J,    '[after(To_SOrb, sec)]{fail = bitor(fail, uint16(8));}', 2);
tr(Search, J,    SGo,   '[k < 3]{k = k + 1;}', 1);
tr(ch,     J,    Hold2, '', 2);

an = Stateflow.Annotation(ch);
an.Text = ['seg = 바깥 상자(임무 구간), mode = 안쪽 동작' newline ...
           '전이 번호 1 = 성공, 2 = 타임아웃 (fail 비트를 세우고 다음 구간으로)'];
an.Position = [30 200 380 60];
end

function s = st(parent, name, label, p)
s = Stateflow.State(parent);
s.Name = name;
s.LabelString = label;
s.Position = p;
end

function t = tr(parent, src, dst, label, order)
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
end
