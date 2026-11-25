function tp_stop(mdl)
%TP_STOP  가제보에 붙는 모델의 StopFcn. 추력 0 을 보냄
%   가제보 추진기 플러그인은 명령이 끊기면 마지막 값을 유지함 (2026-11-25 run_all 시험에서도 확인)
%   그래서 모델이 멈춘 뒤에도 배가 계속 감. 끝에서 0 을 다섯 번 보냄
%   출처: 강의 저장소 TP_manual/TP_manual_stop.m
try
    nd = ros2node(sprintf('/tp_stop_%d', randi(9999)));
    for side = {'left', 'right', 'bow'}
        pb  = ros2publisher(nd, ['/wamv/thrusters/' side{1} '/thrust'], 'std_msgs/Float64');
        msg = ros2message(pb);  msg.data = 0;
        for k = 1:5, send(pb, msg); pause(0.05); end
    end
    clear pb nd
    fprintf('[%s] 추력 0 보냄 (left, right, bow)\n', mdl);
catch e
    warning('tp:stop', '추력 0 을 못 보냄: %s', e.message);
end
end
