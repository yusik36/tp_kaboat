function ss = add_thrusters(m, pos)
%ADD_THRUSTERS  Thrusters 부시스템: 추력 FL FR FB [N] 을 가제보로 발행
%
%   입력 포트 1 FL, 2 FR, 3 FB
%   토픽 /wamv/thrusters/{left,right,bow}/thrust (std_msgs/Float64)
%   가제보 추진기 플러그인은 명령이 끊기면 마지막 값을 유지함 → tp_stop.m 이 끝에서 0 을 보냄
%   출처: 강의 저장소 TP_manual/build_tp_manual.m 의 addThrusters

ss = [m '/Thrusters'];
add_block('built-in/Subsystem', ss, 'Position', pos);
side = {'left','right','bow'};  tag = {'L','R','B'};  in = {'FL','FR','FB'};
for k = 1:3
    y = 40 + (k-1)*200;
    add_block('simulink/Sources/In1', [ss '/' in{k}], 'Port', num2str(k), 'Position', [40 y+60 70 y+80]);
    add_block('ros2lib/Blank Message', [ss '/Blank' tag{k}], 'Position', [120 y 230 y+40]);
    set_param([ss '/Blank' tag{k}], 'entityType', 'std_msgs/Float64', ...
              'messageType', 'std_msgs/Float64', 'SampleTime', 'Ts_ctrl');
    add_block('simulink/Signal Routing/Bus Assignment', [ss '/Asg' tag{k}], 'Position', [360 y-10 420 y+100]);
    set_param([ss '/Asg' tag{k}], 'AssignedSignals', 'data');
    add_block('ros2lib/Publish', [ss '/Pub' tag{k}], 'Position', [540 y+15 650 y+55]);
    set_param([ss '/Pub' tag{k}], 'topicSource', 'Specify your own', ...
              'topic', ['/wamv/thrusters/' side{k} '/thrust'], 'messageType', 'std_msgs/Float64');
    add_line(ss, ['Blank' tag{k} '/1'], ['Asg' tag{k} '/1'], 'autorouting', 'on');
    add_line(ss, [in{k} '/1'],          ['Asg' tag{k} '/2'], 'autorouting', 'on');
    add_line(ss, ['Asg' tag{k} '/1'],   ['Pub' tag{k} '/1'], 'autorouting', 'on');
end
end
