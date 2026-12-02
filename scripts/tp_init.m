function tp_init(mdl)
%TP_INIT  가제보에 붙는 모델의 InitFcn. 틀려도 오류 메시지가 없는 것들을 미리 막음
%   1. setup 값이 베이스 워크스페이스에 있는가 (없으면 setup 실행)
%   2. Domain ID: Simulink 블록은 ROS 네트워크 프로필, ros2 함수는 환경변수를 봄
%   3. 토픽: GPS · 오도메트리 · 선수추진기 토픽이 보이는가
%   4. RTF: 가제보가 실시간의 몇 배로 도는지 재서 그 값을 페이싱 비율로 둠
%   출처: 강의 저장소 TP_manual/TP_manual_init.m

if evalin('base', 'exist(''Ts_ctrl'',''var'')') ~= 1
    evalin('base', 'setup');
end
dom = evalin('base', 'ros_domain_id');

dom_prof = [];
try
    prof = getpref('ROS_Toolbox', 'ROS_NetworkAddress_Profiles');
    dom_prof = double(prof{1}.DomainID);
catch
end
if ~isempty(dom_prof) && dom_prof ~= str2double(dom)
    error('tp:domain', ['Simulink ROS 프로필의 Domain ID 는 %d, setup.m 의 ros_domain_id 는 %s.\n' ...
          '  Simulink 툴스트립 시뮬레이션 -> ROS 네트워크 에서 Domain ID 를 %s 로 바꾸고 다시 Run'], ...
          dom_prof, dom, dom);
end
setenv('ROS_DOMAIN_ID', dom);

fprintf('\n[%s] 준비 1/2: ROS_DOMAIN_ID = %s, 토픽 확인\n', mdl, getenv('ROS_DOMAIN_ID'));
need = {'/wamv/thrusters/bow/thrust', '/wamv/sensors/gps/gps/fix', ...
        '/wamv/sensors/position/ground_truth_odometry'};
for k = 1:10                     % DDS 탐색이 늦으면 한 번에 다 안 보임 (12-02 노드가 늘자 두 번 연속 놓침) -> 20 s 까지 다시 봄
    tl = ros2('topic', 'list');
    miss = need(~ismember(need, tl));
    if isempty(miss), break, end
    fprintf('     아직 안 보임: %s (%d/10)\n', strjoin(miss, ', '), k);
    pause(2);
end
if ~isempty(miss)
    error('tp:topics', ['토픽이 안 보임: %s\n' ...
          '  - WSL 에서 bash run_all.sh 를 띄웠는가\n' ...
          '  - 띄운 터미널의 ROS_DOMAIN_ID 가 %s 인가'], strjoin(miss, ', '), dom);
end

fprintf('[%s] 준비 2/2: RTF 측정 (5 초)\n', mdl);
nd = ros2node(sprintf('/tp_rtf_probe_%d', randi(9999)));
sb = ros2subscriber(nd, need{3}, 'nav_msgs/Odometry');
m0 = receive(sb, 15);  w = tic;
pause(5);
m1 = receive(sb, 15);  tw = toc(w);
t0 = double(m0.header.stamp.sec) + double(m0.header.stamp.nanosec)*1e-9;
t1 = double(m1.header.stamp.sec) + double(m1.header.stamp.nanosec)*1e-9;
clear sb nd
RTF = (t1 - t0)/tw;
assignin('base', 'TP_RTF', RTF);
set_param(mdl, 'EnablePacing', 'on', 'PacingRate', sprintf('%.3f', min(max(RTF, 0.1), 1.0)));
fprintf('     배 위치 (동 %.2f, 북 %.2f) m, RTF = %.3f (페이싱 비율로 씀)\n', ...
        m0.pose.pose.position.x, m0.pose.pose.position.y, RTF);
end
