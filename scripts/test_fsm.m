%% test_fsm.m  MissionFSM 전이 순서 시험 (가제보 없음)
%  시나리오 1: 모든 조건이 제때 섬 → seg 0~7, mode 0~13 이 정해진 순서대로
%  시나리오 2~4: 한 mode 에서 멈춤 → 타임아웃으로 넘어가고 fail 비트가 섬
%  합격 기준: 각 시나리오의 mode 순서와 fail 값이 기대값과 같음

root = fileparts(fileparts(mfilename('fullpath')));
addpath(root);
setup;            % run() 은 \\wsl.localhost 경로의 스크립트를 못 엶. 경로에 올리고 이름으로 부름
addpath(fullfile(root, 'simulink'));
build_fsm_test();
mdl = 'tp_fsm_test';
load_system(mdl);

% 시험 시간을 줄이려고 타임아웃을 짧게 줌 (setup.m 값과 무관하게 논리만 봄)
To_Gate = 10; To_Hold = 6; To_Dock = 15; To_SGo = 6; To_SOrb = 8; To_Avoid = 8; N_conf = 10;

full = [0 1 2 3 4 5 6 7 8 9 10 9 10 9 10 11 12 13];
cases = {
%  이름                      stall_mode  기대 mode 순서                          기대 fail
  '정상 완주',                -1,        full,                                    0
  '위치유지 WP1 에서 멈춤',     2,        full,                                    2
  '도킹 정렬에서 멈춤',         5,        [0 1 2 3 4 5 9 10 9 10 9 10 11 12 13],   4
  '부표 선회에서 멈춤',        10,        full,                                    8
};

allpass = true;
for c = 1:size(cases, 1)
    stall_mode = cases{c, 2};
    out = sim(mdl);
    y = out.yout;
    t = y{1}.Values.Time;
    seg  = y{1}.Values.Data(:);
    mode = y{2}.Values.Data(:);
    kk   = y{3}.Values.Data(:);
    bay  = y{4}.Values.Data(:);
    fail = double(y{5}.Values.Data(:));

    ch = [true; diff(mode) ~= 0];              % mode 가 바뀐 순간만
    seq = mode(ch).';
    segseq = seg([true; diff(seg) ~= 0]).';
    ok = isequal(seq, cases{c, 3}) && fail(end) == cases{c, 4};
    allpass = allpass && ok;

    fprintf('\n[%s] %s\n', ternary(ok, '통과', '실패'), cases{c, 1});
    fprintf('  seg  순서: %s\n', mat2str(segseq));
    fprintf('  mode 순서: %s\n', mat2str(seq));
    fprintf('  mode 전이 시각 [s]: %s\n', mat2str(round(t(ch).', 2)));
    fprintf('  최종 k = %d, bay = %d, fail = %d (기대 %d), 끝난 시각 %.2f s\n', ...
            kk(end), bay(end), fail(end), cases{c, 4}, t(find(seg == 7, 1)));
end
fprintf('\n전체: %s\n', ternary(allpass, '통과', '실패'));

function s = ternary(c, a, b)
if c, s = a; else, s = b; end
end
