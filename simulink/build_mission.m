function mdl = build_mission(kind)
%BUILD_MISSION  전 구간 임무 모델을 만든다
%   build_mission('offline')  -> tp_mission_offline.slx  (운동모델, 가제보 없음)
%   build_mission('vrx')      -> tp_mission_vrx.slx      (Navigation + Thrusters, 가제보에 붙음)
%
%   흐름 (좌 -> 우)
%     [Navigation | MotionModel] -> MissionMonitor -> MissionFSM -> Guidance -> Control -> [Thrusters | MotionModel]
%     mode, k, bay 는 단위지연을 거쳐 Monitor·Guidance 로 돌아옴 (W08 ModeDly, 대수 루프 끊기)
%   기록: log_tp (열 순서는 scripts/check_mission.m 머리말)

if nargin < 1, kind = 'offline'; end
vrx = strcmp(kind, 'vrx');
mdl = ['tp_mission_' kind];
here = fileparts(mfilename('fullpath'));
if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl);
if vrx
    load_system('ros2lib');
    set_param(mdl, 'SolverType', 'Fixed-step', 'SolverName', 'FixedStepDiscrete', ...
              'EnablePacing', 'on', 'PacingRate', '1', ...
              'InitFcn', sprintf('tp_init(''%s''); tp_gcs(''init'', ''%s'');', mdl, mdl), ...
              'StopFcn', sprintf('tp_stop(''%s'');', mdl));
else
    set_param(mdl, 'SolverType', 'Fixed-step', 'SolverName', 'ode4');
end
set_param(mdl, 'FixedStep', 'Ts_ctrl', 'StopTime', '900');      % 제한시간 15 분

% --- 1. 배 ----------------------------------------------------------------
if vrx
    add_navigation(mdl, [40 420 180 540]);
    add_thrusters(mdl, [1500 60 1640 220]);
else
    add_motion_model(mdl, [1500 420 1640 560]);
end
add_gate_input(mdl, [40 600 180 700], vrx);     % /tp/gate -> gate_ok gate_chi ... (오프라인판은 0)
add_avoid_input(mdl, [40 760 180 860], vrx);    % W09 /vfh/* -> oa_ok oa_chi oa_u vfh_seen, goal -> /usv/state/goal_enu
add_buoy_input(mdl, [40 920 180 1020], vrx);    % /tp/buoys -> sb_ok sb_x sb_y sb_col (오프라인판은 0)
add_dock_input(mdl, [40 1080 180 1180], vrx);   % /tp/placards -> dk_bay dk_conf (오프라인판은 0)

% --- 2. 판정 플래그 ---------------------------------------------------------
fn(mdl, 'MissionMonitor', [260 60 420 400], strjoin({
'function [gate_cnt, at_pt, hold_ok, align_ok, bay_id, bay_conf, orbit_deg, fin_cross] = MissionMonitor(mode, k, x_n, y_n, psi, u, v, psi_ref, tgt_x, tgt_y, orb_dir, dk_bay, dk_conf, G)'
'[gate_cnt, at_pt, hold_ok, align_ok, bay_id, bay_conf, orbit_deg, fin_cross] = tp_monitor(mode, k, x_n, y_n, psi, u, v, psi_ref, tgt_x, tgt_y, orb_dir, dk_bay, dk_conf, G);'
}, newline), {'G'});

% --- 3. 임무 판단 -----------------------------------------------------------
add_mission_fsm([mdl '/MissionFSM'], [520 60 700 400]);
dly(mdl, 'ModeDly', [760 420 790 445]);
dly(mdl, 'KDly',    [760 470 790 495]);
dly(mdl, 'BayDly',  [760 520 790 545]);

% --- 4. 유도 ----------------------------------------------------------------
fn(mdl, 'Guidance', [880 60 1040 400], strjoin({
'function [x_ref, y_ref, xd_ff, yd_ff, psi_ref, pos_mode, tgt_x, tgt_y, goal_x, goal_y, orb_dir] = Guidance(mode, k, bay, x_n, y_n, psi, gate_ok, gate_chi, oa_ok, oa_chi, oa_u, vfh_seen, sb_ok, sb_x, sb_y, sb_col, G)'
'[x_ref, y_ref, xd_ff, yd_ff, psi_ref, pos_mode, tgt_x, tgt_y, goal_x, goal_y, orb_dir] = tp_guidance(mode, k, bay, x_n, y_n, psi, gate_ok, gate_chi, oa_ok, oa_chi, oa_u, vfh_seen, sb_ok, sb_x, sb_y, sb_col, G);'
}, newline), {'G'});

% --- 5. 제어 ----------------------------------------------------------------
add_control(mdl, [1140 60 1300 400]);

% --- 배선 -------------------------------------------------------------------
nav = {'x_n','y_n','psi','u','v','r'};
for i = 1:6, fr(mdl, nav{i}, 'Mon'); end
fr(mdl, 'nav_ok', 'Fsm');
% Monitor 입력: mode k x_n y_n psi u v psi_ref tgt_x tgt_y
L(mdl, 'ModeDly/1', 'MissionMonitor/1');  L(mdl, 'KDly/1', 'MissionMonitor/2');
for i = 1:5, L(mdl, ['Fr_' nav{i} '_Mon/1'], sprintf('MissionMonitor/%d', 2 + i)); end
L(mdl, 'Guidance/5', 'MissionMonitor/8');
L(mdl, 'Guidance/7', 'MissionMonitor/9');  L(mdl, 'Guidance/8', 'MissionMonitor/10');
L(mdl, 'Guidance/11', 'MissionMonitor/11');
fr(mdl, 'dk_bay', 'Mon');   L(mdl, 'Fr_dk_bay_Mon/1', 'MissionMonitor/12');
fr(mdl, 'dk_conf', 'Mon');  L(mdl, 'Fr_dk_conf_Mon/1', 'MissionMonitor/13');
% FSM 입력: nav_ok gate_cnt at_pt hold_ok align_ok bay_id bay_conf orbit_deg fin_cross
L(mdl, 'Fr_nav_ok_Fsm/1', 'MissionFSM/1');
for i = 1:8, L(mdl, sprintf('MissionMonitor/%d', i), sprintf('MissionFSM/%d', 1 + i)); end
L(mdl, 'MissionFSM/2', 'ModeDly/1');  L(mdl, 'MissionFSM/3', 'KDly/1');  L(mdl, 'MissionFSM/4', 'BayDly/1');
% Guidance 입력: mode k bay x_n y_n psi
L(mdl, 'ModeDly/1', 'Guidance/1');  L(mdl, 'KDly/1', 'Guidance/2');  L(mdl, 'BayDly/1', 'Guidance/3');
for i = 1:3, fr(mdl, nav{i}, 'Gd'); L(mdl, ['Fr_' nav{i} '_Gd/1'], sprintf('Guidance/%d', 3 + i)); end
fr(mdl, 'gate_ok', 'Gd');   L(mdl, 'Fr_gate_ok_Gd/1', 'Guidance/7');
fr(mdl, 'gate_chi', 'Gd');  L(mdl, 'Fr_gate_chi_Gd/1', 'Guidance/8');
oat = {'oa_ok','oa_chi','oa_u','vfh_seen'};
for i = 1:4, fr(mdl, oat{i}, 'Gd'); L(mdl, ['Fr_' oat{i} '_Gd/1'], sprintf('Guidance/%d', 8 + i)); end
sbt = {'sb_ok','sb_x','sb_y','sb_col'};
for i = 1:4, fr(mdl, sbt{i}, 'Gd'); L(mdl, ['Fr_' sbt{i} '_Gd/1'], sprintf('Guidance/%d', 12 + i)); end
gt(mdl, 'orb_dir', 'Guidance/11');
gt(mdl, 'goal_x', 'Guidance/9');  gt(mdl, 'goal_y', 'Guidance/10');
% 12-02 가산 F3: 음성 "정지" -> 제자리 유지. GCS 출력 llm_cmd(5) = ai_flags 의 비트 3(값 4)이 켜지면
%   켜진 순간의 위치·선수각을 잡아 위치 유지(pos_mode 1). 꺼지면 유도 출력을 그대로 넘김 (기본: 늘 꺼짐)
%   GCS 입력에 FL·FR·FB 가 있어 단위지연을 거쳐 읽음
fn(mdl, 'VoiceHold', [1065 60 1115 400], strjoin({
'function [x_ref, y_ref, xd_ff, yd_ff, psi_ref, pos_mode, hold] = VoiceHold(xr, yr, xd, yd, pr, pm, lc, x_n, y_n, psi)'
'persistent on hx hy hp'
'if isempty(on), on = false; hx = 0; hy = 0; hp = 0; end'
'hold = double(bitand(uint32(max(lc(5), 0)), uint32(4)) > 0);'
'if hold > 0.5 && ~on, hx = x_n; hy = y_n; hp = psi; end'
'on = hold > 0.5;'
'if on'
'    x_ref = hx; y_ref = hy; xd_ff = 0; yd_ff = 0; psi_ref = hp; pos_mode = 1;'
'else'
'    x_ref = xr; y_ref = yr; xd_ff = xd; yd_ff = yd; psi_ref = pr; pos_mode = pm;'
'end'
}, newline), {});
add_block('simulink/Signal Routing/From', [mdl '/Fr_llm_cmd_Hold'], 'GotoTag', 'llm_cmd', 'ShowName', 'off', ...
          'Position', [960 430 1010 445]);
add_block('simulink/Discrete/Unit Delay', [mdl '/HoldCmdDly'], 'SampleTime', 'Ts_ctrl', 'InitialCondition', '0', ...
          'Position', [1025 430 1050 450]);
L(mdl, 'Fr_llm_cmd_Hold/1', 'HoldCmdDly/1');  L(mdl, 'HoldCmdDly/1', 'VoiceHold/7');
for i = 1:3, fr(mdl, nav{i}, 'Hold'); L(mdl, ['Fr_' nav{i} '_Hold/1'], sprintf('VoiceHold/%d', 7 + i)); end
for i = 1:6, L(mdl, sprintf('Guidance/%d', i), sprintf('VoiceHold/%d', i)); end
for i = 1:6, L(mdl, sprintf('VoiceHold/%d', i), sprintf('Control/%d', i)); end
% 12-09 가산 F4: residual RL 을 켤지. Hold 모드(2 HoldWP1, 11 HoldWP2) 에서만, 기본 켬
%   GCS [RL] 버튼으로 끄면 ai_flags 비트 4(값 8) 가 켜짐 -> PID 단독. G.use_rl = 0 이면 늘 끔
%   목표점 2 m 안에서만 개입하는 조건은 Control/Residual (tp_residual.m) 이 봄
fn(mdl, 'RLGate', [1065 440 1115 500], strjoin({
'function rl_on = RLGate(mode, lc, G)'
'rl_on = 0;'
'if G.use_rl > 0.5 && (mode == 2 || mode == 11) && bitand(uint32(max(lc(5), 0)), uint32(8)) == 0'
'    rl_on = 1;'
'end'
}, newline), {'G'});
L(mdl, 'ModeDly/1', 'RLGate/1');  L(mdl, 'HoldCmdDly/1', 'RLGate/2');
L(mdl, 'RLGate/1', 'Control/7');
gt(mdl, 'voice_hold', 'VoiceHold/7');
dst = 'Thrusters';  if ~vrx, dst = 'MotionModel'; end
for i = 1:3, L(mdl, sprintf('Control/%d', i), sprintf('%s/%d', dst, i)); end

% --- GCS (모니터링 전용) 와 태그 ---------------------------------------------
gt(mdl, 'seg', 'MissionFSM/1');  gt(mdl, 'mode', 'MissionFSM/2');  gt(mdl, 'k', 'MissionFSM/3');
gt(mdl, 'bay', 'MissionFSM/4');
gt(mdl, 'orbit_deg', 'MissionMonitor/7');      % GCS 상태판 (선회 진행)
add_block('simulink/Signal Attributes/Data Type Conversion', [mdl '/FailTag'], 'OutDataTypeStr', 'double', ...
          'Position', [760 300 790 320]);
L(mdl, 'MissionFSM/5', 'FailTag/1');  gt(mdl, 'fail', 'FailTag/1');
gt(mdl, 'x_ref', 'Guidance/1');  gt(mdl, 'y_ref', 'Guidance/2');  gt(mdl, 'psi_ref', 'Guidance/5');
gt(mdl, 'pos_mode', 'Guidance/6');
gt(mdl, 'FL', 'Control/1');  gt(mdl, 'FR', 'Control/2');  gt(mdl, 'FB', 'Control/3');
add_gcs(mdl, [1500 700 1640 820], vrx);

% --- 6. 기록 ----------------------------------------------------------------
%  1 seg 2 mode 3 k 4 bay 5 fail | 6 x_n 7 y_n 8 psi 9 u 10 v 11 r | 12 x_ref 13 y_ref 14 psi_ref
%  15 u_cmd 16 v_cmd | 17 FL 18 FR 19 FB | 20 gate_cnt 21 at_pt 22 hold_ok 23 align_ok 24 orbit_deg
%  25 fin_cross 26 pos_mode 27 nav_ok 28 x_true 29 y_true 30 contacts
%  31 gate_ok 32 gate_npass (인지로 센 통과 수) 33 gate_state (0 LOST 1 OK 2 ONE_SIDE 3 BLOCKED)
%  34 oa_ok (회피 침로 사용) 35 vfh_seen (회피기 붙음)
%  36 sb_ok (탐색 부표 인지) 37 orb_dir (선회 방향 +1 시계 -1 반시계) 38 sb_col (본 색 1 빨강 2 초록 3 노랑)
%  39 dk_bay (지정 표식으로 본 베이, 0 못 봄) 40 dk_conf (그 표 수)
%  41 voice_hold (가산 F3 음성 정지로 제자리 유지 중 1)
%  42 rl_act (가산 F4 residual 개입 중 1) 43 rl_dN 44 rl_dE (보정력 북·동 [N])
add_block('simulink/Signal Routing/Mux', [mdl '/LogMux'], 'Inputs', '44', 'Position', [1760 40 1770 900]);
add_block('simulink/Signal Attributes/Data Type Conversion', [mdl '/FailDbl'], 'OutDataTypeStr', 'double', ...
          'Position', [1680 120 1720 140]);
for i = 1:4, L(mdl, sprintf('MissionFSM/%d', i), sprintf('LogMux/%d', i)); end
L(mdl, 'MissionFSM/5', 'FailDbl/1');  L(mdl, 'FailDbl/1', 'LogMux/5');
for i = 1:6, fr(mdl, nav{i}, 'Log'); L(mdl, ['Fr_' nav{i} '_Log/1'], sprintf('LogMux/%d', 5 + i)); end
L(mdl, 'Guidance/1', 'LogMux/12');  L(mdl, 'Guidance/2', 'LogMux/13');  L(mdl, 'Guidance/5', 'LogMux/14');
fr(mdl, 'u_cmd', 'Log');  L(mdl, 'Fr_u_cmd_Log/1', 'LogMux/15');
fr(mdl, 'v_cmd', 'Log');  L(mdl, 'Fr_v_cmd_Log/1', 'LogMux/16');
for i = 1:3, L(mdl, sprintf('Control/%d', i), sprintf('LogMux/%d', 16 + i)); end
L(mdl, 'MissionMonitor/1', 'LogMux/20');  L(mdl, 'MissionMonitor/2', 'LogMux/21');
L(mdl, 'MissionMonitor/3', 'LogMux/22');  L(mdl, 'MissionMonitor/4', 'LogMux/23');
L(mdl, 'MissionMonitor/7', 'LogMux/24');  L(mdl, 'MissionMonitor/8', 'LogMux/25');
L(mdl, 'Guidance/6', 'LogMux/26');
fr(mdl, 'nav_ok', 'Log');  L(mdl, 'Fr_nav_ok_Log/1', 'LogMux/27');
fr(mdl, 'x_true', 'Log');  L(mdl, 'Fr_x_true_Log/1', 'LogMux/28');
fr(mdl, 'y_true', 'Log');  L(mdl, 'Fr_y_true_Log/1', 'LogMux/29');
fr(mdl, 'contacts', 'Log');  L(mdl, 'Fr_contacts_Log/1', 'LogMux/30');
fr(mdl, 'gate_ok', 'Log');     L(mdl, 'Fr_gate_ok_Log/1', 'LogMux/31');
fr(mdl, 'gate_npass', 'Log');  L(mdl, 'Fr_gate_npass_Log/1', 'LogMux/32');
fr(mdl, 'gate_state', 'Log');  L(mdl, 'Fr_gate_state_Log/1', 'LogMux/33');
fr(mdl, 'oa_ok', 'Log');       L(mdl, 'Fr_oa_ok_Log/1', 'LogMux/34');
fr(mdl, 'vfh_seen', 'Log');    L(mdl, 'Fr_vfh_seen_Log/1', 'LogMux/35');
fr(mdl, 'sb_ok', 'Log');       L(mdl, 'Fr_sb_ok_Log/1', 'LogMux/36');
fr(mdl, 'orb_dir', 'Log');     L(mdl, 'Fr_orb_dir_Log/1', 'LogMux/37');
fr(mdl, 'sb_col', 'Log');      L(mdl, 'Fr_sb_col_Log/1', 'LogMux/38');
fr(mdl, 'dk_bay', 'Log');      L(mdl, 'Fr_dk_bay_Log/1', 'LogMux/39');
fr(mdl, 'dk_conf', 'Log');     L(mdl, 'Fr_dk_conf_Log/1', 'LogMux/40');
fr(mdl, 'voice_hold', 'Log');  L(mdl, 'Fr_voice_hold_Log/1', 'LogMux/41');
fr(mdl, 'rl_act', 'Log');      L(mdl, 'Fr_rl_act_Log/1', 'LogMux/42');
fr(mdl, 'rl_dN', 'Log');       L(mdl, 'Fr_rl_dN_Log/1', 'LogMux/43');
fr(mdl, 'rl_dE', 'Log');       L(mdl, 'Fr_rl_dE_Log/1', 'LogMux/44');
add_block('simulink/Sinks/To Workspace', [mdl '/log_tp'], 'VariableName', 'log_tp', ...
          'SaveFormat', 'Timeseries', 'SampleTime', 'Ts_ctrl', 'Position', [1830 450 1910 480]);
L(mdl, 'LogMux/1', 'log_tp/1');

% 종료 상태(seg 7)에 들어가고 10 s 뒤 멈춤
add_block('simulink/Sources/Constant', [mdl '/Seven'], 'Value', '7', 'Position', [520 600 560 620]);
add_block('simulink/Logic and Bit Operations/Relational Operator', [mdl '/IsFin'], 'Operator', '>=', ...
          'Position', [600 590 630 630]);
add_block('simulink/Discrete/Discrete-Time Integrator', [mdl '/FinTime'], 'SampleTime', 'Ts_ctrl', ...
          'Position', [680 590 720 630]);
add_block('simulink/Logic and Bit Operations/Compare To Constant', [mdl '/After10'], 'relop', '>=', 'const', '10', ...
          'Position', [760 590 800 630]);
add_block('simulink/Sinks/Stop Simulation', [mdl '/Stop'], 'Position', [860 595 890 625]);
add_block('simulink/Signal Attributes/Data Type Conversion', [mdl '/FinDbl'], 'OutDataTypeStr', 'double', ...
          'Position', [640 650 670 670]);
L(mdl, 'MissionFSM/1', 'IsFin/1');  L(mdl, 'Seven/1', 'IsFin/2');
L(mdl, 'IsFin/1', 'FinDbl/1');  L(mdl, 'FinDbl/1', 'FinTime/1');
L(mdl, 'FinTime/1', 'After10/1');  L(mdl, 'After10/1', 'Stop/1');

f = fullfile(here, [mdl '.slx']);
try
    save_system(mdl, f);
    fprintf('만듦: %s\n', f);
catch e
    fprintf('메모리에만 만듦 (저장 실패: %s)\n', e.message);
end
end

function fn(mdl, name, p, code, params)
add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/' name], 'Position', p);
rt = sfroot;
em = rt.find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/' name]);
em.Script = code;
em.ChartUpdate = 'DISCRETE';      % persistent 변수를 쓰므로 이산으로 (오프라인판은 연속 적분기가 섞임)
em.SampleTime  = 'Ts_ctrl';
for i = 1:numel(params)
    d = em.find('-isa', 'Stateflow.Data', 'Name', params{i});
    d.Scope = 'Parameter';
    d.Tunable = false;
end
end

function gt(mdl, tag, src)
persistent y
if isempty(y), y = 0; end
y = mod(y + 30, 900);
add_block('simulink/Signal Routing/Goto', [mdl '/Go_' tag], 'GotoTag', tag, 'TagVisibility', 'global', ...
          'ShowName', 'off', 'Position', [1900 600+y 1960 615+y]);
L(mdl, src, ['Go_' tag '/1']);
end

function dly(mdl, name, p)
add_block('simulink/Discrete/Unit Delay', [mdl '/' name], 'SampleTime', 'Ts_ctrl', ...
          'InitialCondition', '0', 'Position', p);
end

function fr(mdl, tag, suffix)
persistent y
if isempty(y), y = 0; end
y = mod(y + 30, 1200);
add_block('simulink/Signal Routing/From', [mdl '/Fr_' tag '_' suffix], 'GotoTag', tag, ...
          'ShowName', 'off', 'Position', [100 700+y 160 715+y]);
end

function L(mdl, a, b)
add_line(mdl, a, b, 'autorouting', 'on');
end
