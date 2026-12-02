function ss = add_gcs(m, pos, vrx)
%ADD_GCS  GCS 부시스템: 태그를 모아 scripts/tp_gcs.m 에 넘김 (그림은 extrinsic, 모니터링 전용)
%   함께 만드는 것: 접촉 횟수 태그 'contacts'
%     vrx      /tp/contacts (std_msgs/Int32, ros2/tp_contacts.py 가 냄) 구독
%     offline  0
%   Mux 순서는 tp_gcs.m 머리말의 표와 같음

ss = [m '/GCS'];
add_block('built-in/Subsystem', ss, 'Position', pos);
tags = {'x_n','y_n','psi','u','v','r','FL','FR','FB','x_ref','y_ref','psi_ref','u_cmd','v_cmd', ...
        'seg','mode','k','bay','fail','nav_ok','contacts','pos_mode', ...
        'sb_col','orb_dir','orbit_deg','dk_conf'};      % 11-30: 탐색 본 색·방향·선회각, 도킹 표 수
add_block('simulink/Signal Routing/Mux', [ss '/Mux'], 'Inputs', num2str(numel(tags)), ...
          'Position', [300 20 310 20+numel(tags)*30]);
for i = 1:numel(tags)
    y = 20 + (i-1)*30;
    add_block('simulink/Signal Routing/From', [ss '/Fr_' tags{i}], 'GotoTag', tags{i}, ...
              'Position', [120 y 200 y+18]);
    add_line(ss, ['Fr_' tags{i} '/1'], sprintf('Mux/%d', i), 'autorouting', 'on');
end
add_block('simulink/Sources/Digital Clock', [ss '/Clk'], 'SampleTime', 'Ts_ctrl', 'Position', [300 720 340 750]);
add_block('simulink/User-Defined Functions/MATLAB Function', [ss '/GcsFcn'], 'Position', [420 300 560 420]);
rt = sfroot;
em = rt.find('-isa', 'Stateflow.EMChart', 'Path', [ss '/GcsFcn']);
em.Script = strjoin({
'function c = GcsFcn(v, t)'
'%#codegen'
'% 그림은 코드 생성 대상이 아니므로 extrinsic 으로 tp_gcs 를 부름 (강의 TP_manual GcsFcn 과 같은 방식)'
'% 반환 c = [seq valid color shape ai_flags]: 가산 F1 LLM 띠의 도킹 표식 지시 + GCS 에서 켠 가산 기능 비트'
'coder.extrinsic(''tp_gcs'');'
'c = zeros(1, 5);'
'c = tp_gcs(v, t);'
}, newline);
em.ChartUpdate = 'DISCRETE';  em.SampleTime = 'Ts_ctrl';
add_line(ss, 'Mux/1', 'GcsFcn/1', 'autorouting', 'on');
add_line(ss, 'Clk/1', 'GcsFcn/2', 'autorouting', 'on');
% 12-02 가산 F1: LLM 지시 -> 태그 llm_cmd (DockIn 이 단위지연을 거쳐 읽음: GCS 입력에 dk_conf 가 있어 대수 루프)
add_block('simulink/Signal Routing/Goto', [ss '/Go_llm_cmd'], 'GotoTag', 'llm_cmd', ...
          'TagVisibility', 'global', 'Position', [620 345 700 370]);
add_line(ss, 'GcsFcn/1', 'Go_llm_cmd/1', 'autorouting', 'on');

% 접촉 횟수
if vrx
    add_block('ros2lib/Subscribe', [ss '/ContactSub'], 'Position', [20 800 150 860]);
    set_param([ss '/ContactSub'], 'topicSource', 'Specify your own', 'topic', '/tp/contacts', ...
              'messageType', 'std_msgs/Int32', 'sampleTime', 'Ts_ctrl');
    add_block('simulink/Signal Routing/Bus Selector', [ss '/SelC'], 'Position', [200 820 240 850]);
    set_param([ss '/SelC'], 'OutputSignals', 'data');
    add_block('simulink/Signal Attributes/Data Type Conversion', [ss '/CDbl'], 'OutDataTypeStr', 'double', ...
              'Position', [280 820 320 850]);
    add_block('simulink/Sinks/Terminator', [ss '/NewC'], 'Position', [200 780 220 800]);
    add_line(ss, 'ContactSub/1', 'NewC/1', 'autorouting', 'on');
    add_line(ss, 'ContactSub/2', 'SelC/1', 'autorouting', 'on');
    add_line(ss, 'SelC/1', 'CDbl/1', 'autorouting', 'on');
    src = 'CDbl/1';
else
    add_block('simulink/Sources/Constant', [ss '/Zero'], 'Value', '0', 'Position', [280 820 320 850]);
    src = 'Zero/1';
end
add_block('simulink/Signal Routing/Goto', [ss '/Go_contacts'], 'GotoTag', 'contacts', ...
          'TagVisibility', 'global', 'Position', [380 820 460 845]);
add_line(ss, src, 'Go_contacts/1', 'autorouting', 'on');
end
