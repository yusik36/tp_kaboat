function run_hold_test_teleport()
%RUN_HOLD_TEST_TELEPORT  run_hold_test 가 StartFcn 으로 부름 (주행 직전): tools/hold_teleport.sh 실행
%   추진기 0 -> WP1 유지점(동 -3, 북 10, 북향) 으로 순간이동
root = fileparts(fileparts(mfilename('fullpath')));
lin = regexprep(strrep(root, '\', '/'), '^//wsl(\.localhost|\$)/[^/]+', '');    % \\wsl.localhost\Ubuntu-22.04\home\.. -> /home/..
[~, msg] = system(sprintf('wsl -d Ubuntu-22.04 -- bash -l "%s/tools/hold_teleport.sh"', lin));
fprintf('  %s\n', strtrim(msg));
end
