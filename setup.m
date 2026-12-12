%% setup.m  경로·파라미터를 한 번에 올림
%  MATLAB 에서 이 파일을 실행한 뒤 Simulink 모델을 Run
%  좌표: 임무 지점은 요구조건 문서와 같은 ENU(동 x_e, 북 y_e)로 적고,
%        여기서 한 번만 NED(북 x_n, 동 y_n)로 바꿈. 모델 안은 전부 NED

root = fileparts(mfilename('fullpath'));
addpath(fullfile(root, 'simulink'), fullfile(root, 'scripts'));

%% ROS 2
% Simulink 블록은 ROS 네트워크 프로필, MATLAB ros2* 함수는 환경변수를 봄 (W09 교훈)
ros_domain_id = '7';
setenv('ROS_DOMAIN_ID', ros_domain_id);

%% 항법 (TP_manual_setup.m 과 같은 값)
lat0  = 35.1862095;   % [deg] 가제보 ENU 원점(동 0, 북 0)의 위도
lon0  = 128.5665903;  % [deg] 경도
d_gps = 0.85;         % [m]   GPS 안테나가 선체 중심 뒤로 떨어진 거리

%% 시간
Ts_ctrl = 0.05;            % 차트·제어 주기 [s] (W08 관례)

%% 제어 (W06_setup.m 의 8단 NED 전략 값 그대로)
Kp_ned    = 0.4;            % 위치 오차 -> NED 속도 지령 [1/s]
V_ned_max = 0.6;            % 위치 mode 속도 지령 크기 한계 [m/s] (횡으로 낼 수 있는 한계 v_max)
a_cmd_max = 100;            % 추종 mode 속도 지령 변화율 한계 [m/s^2]. 100 = 사실상 끔
m_ff      = 0;              % 가속도 앞먹임 질량 [kg]. 0 = 끔
%   12-12 D5 시험: a_cmd_max 1.0 + m_ff 400 이면 D5 0.182~0.186 (기준 0.2 안) 이지만 5회 종료 445.9~464.5 s,
%   1회 HoldWP2 시간초과 -> 완주·시간 점수를 잃어 기본은 끔 (docs/rep5_results.md 12-12 절)
Kp_vn = 300;  Ki_vn = 100;  % NED 속도 PI (북·동 같은 게인)
Kb    = Ki_vn / Kp_vn;      % 안티와인드업 역계산 이득 [1/s] (Astrom 권고 Ti 와 같게)
Kp_psi = 400; Kd_psi = 200; % 선수각 P-D: N = Kp*ssa(psi_ref - psi) - Kd*r

%% 추진기 (W06_setup.m)
half_beam = 1.027135;       % 선미 좌·우 추진기 반폭 [m]
l_bow     = 0.75;           % 선수추진기 위치 (중심에서 앞) [m]
F_max     = 500;            % 선미 추진기 한계 [N]
F_bow_max = 250;            % 선수추진기 한계 [N]
alloc_prm = [half_beam; l_bow; F_max; F_bow_max];

%% 임무 지점 (ENU, 요구조건 3장)
enu.start  = [  0.0, -32.0];
enu.wp1    = [  0.0,  10.0];
enu.wp2    = [-20.0, -14.0];
enu.gate_y = [-26.0, -20.5, -15.0, -9.5, -4.0, 1.5];   % 게이트 6쌍의 북 좌표
enu.gate_x = [  0.0,   2.6,   2.6,  0.0, -2.6, -2.6];  % 게이트 6쌍의 중심 동 좌표
enu.bay_x  = [-8.6, 0.0, 8.6];                         % 도킹 베이 중심 (서, 가운데, 동)
enu.bay_y_in   = 22.5;                                 % 베이 입구 북 좌표
enu.bay_y_back = 29.8;                                 % 베이 뒷벽 북 좌표
enu.dock_look  = [0.0, 14.0];                          % 표식 관측점 (12 m 안에서 모양 판정)
enu.buoy   = [-31, 28; -57, 23; -42, 7];               % 탐색 순서: 빨강, 초록, 노랑
buoy_dir   = [ +1; +1; -1 ];                           % +1 시계(우현선회), -1 반시계(좌현선회)
enu.fin_x  = -70.0;                                    % 종료선 동 좌표
fence_enu  = [-70, -30, -46, -8];                      % 가상경계선 [동 최소, 동 최대, 북 최소, 북 최대]

enu2ned = @(p) [p(:,2), p(:,1)];                       % [x_e y_e] -> [x_n y_n]
ned.start     = enu2ned(enu.start);
ned.wp1       = enu2ned(enu.wp1);
ned.wp2       = enu2ned(enu.wp2);
ned.gates     = enu2ned([enu.gate_x(:), enu.gate_y(:)]);
ned.dock_look = enu2ned(enu.dock_look);
ned.buoy      = enu2ned(enu.buoy);

%% 판정 문턱 (채점 문턱보다 빡빡하게)
R_hold   = 3.0;    % 위치유지 반경 [m]        (채점 5 m)
V_hold   = 0.08;   % 정지 속력 [m/s]          (채점 0.1 m/s)
T_hold   = 5.5;    % 연속 유지 시간 [s]       (채점 5 s. 11-30: 6 -> 5.5)
R_orbit  = 4.5;    % 탐색 선회 반경 [m] (11-30 시간 단축: 5 -> 4.5. 4 는 오프라인에서 선체-부표 0.43 m)
psi_tol  = 5;      % 도킹 정렬 자세오차 [deg]
U_align  = 0.20;   % 도킹 정렬 전진속력 [m/s] (채점 0.25 m/s)
N_conf   = 10;     % 베이 결정에 필요한 지정 표식 관측 수 (/tp/placards 10 Hz -> 약 1 s)

%% 상태 타임아웃 [s] (안전장치. 1단계 실측 뒤 조정)
%  타임아웃은 구간(바깥 상자) 단위로 걸고, 탐색만 부표마다 검.
%  구간 안 어디서 멈췄는지는 mode 로그로 보임. 넘기면 fail 비트를 세우고 다음 구간으로 감
To_Gate  = 60;     % GateRun
To_Hold  = 60;     % HoldWP1, HoldWP2 각각
To_Dock  = 200;    % Dock 전체 (선택~빠져나옴)
To_SGo   = 60;     % 부표 하나로 가는 데
To_SOrb  = 120;    % 부표 하나를 도는 데 (옆걸음 선회 0.5 m/s 면 둘레 31.4 m 에 63 s + 램프·정렬)
To_Avoid = 180;    % Avoid

%  fail 비트: GateRun 1, HoldWP1 2, Dock 4, Search 8, HoldWP2 16, Avoid 32

%  구간 단독 시험: 0 = 채점 주행(GateRun 부터), 5 = HoldWP2 부터 (배를 goto wp2 로 옮긴 뒤, scripts/run_avoid_only.m)
%  채점 전에는 반드시 0. setup 을 다시 부르면 0 으로 돌아옴
if ~exist('Start_seg_keep', 'var') || ~Start_seg_keep, Start_seg = 0; end

%% 오프라인 운동모델 (TP_manual_setup.m 5절, W06 과 같은 값)
m_usv = 226.5;   Izz = 653;
Xu = 100;  Xuu = 150;  Yv = 100;  Yvv = 100;  Nr = 800;  Nrr = 800;
usv_p = [m_usv; Izz; Xu; Xuu; Yv; Yvv; Nr; Nrr; half_beam; l_bow];
x0_off = [0; 0; 0; ned.start(1); ned.start(2); 0];     % [u v r x_n y_n psi] 출발선, 북향

%% 유도·판정 파라미터 구조체 G (tp_guidance.m, tp_monitor.m 이 씀). 좌표는 전부 NED
%  1단계 뼈대: 문서에 나온 좌표를 그대로 따라감. 인지(표식·VFH)는 2단계에서 갈아 끼움
psi_W = -pi/2;                                         % 서향 (NED)
G = struct();
G.Kp_ned  = Kp_ned;
G.U_gate  = 1.2;     % 항로추종 속력 [m/s] (11-30: 0.8 -> 1.2)
G.U_tr    = 1.3;     % 이동 속력 [m/s] (11-30: 1.0 -> 1.3)
G.U_orbit = 0.8;     % 부표 선회 속력 [m/s]
G.U_avoid = 1.2;     % 장애물 구간 속력 [m/s] (11-30: 0.7 -> 1.0 -> 1.2)
G.U_oa_min = 0.8;    % 회피기가 침로를 잡을 때 속력 바닥 [m/s] (11-30. 예전 0.3)
G.oa_turn  = 30*pi/180;  % 회피 침로-선수 차이가 이만큼이면 바닥 0 [rad]
G.R_oa_slow = 5.0;   % 꺾는 경유점(통로) 이 안이면 바닥 0 [m]
G.V_crab  = 0.35;    % 옆걸음 기준점이 미끄러지는 속력 [m/s] (계단 지령 대신 램프, D6)
G.V_exit  = 0.6;     % 베이에서 나올 때 기준점 속력 [m/s] (11-30 시간 단축. 들어갈 때만 D6 채점)
G.slow    = 0.25;    % 이동 속력 = min(U_tr, slow*남은거리) — 정지점 앞 감속 [1/s]
G.R_goto  = 3.0;     % 이보다 가까우면 위치 mode 로 바꿈 [m]
G.Delta   = 4.0;     % LOS 전방거리 [m] (게이트 간격 5.5 m 에 맞춰 W08 의 10 보다 짧게)
G.R_los   = 2.5;     % LOS 경로점 수락반경 [m]
G.use_gate_percep = 1;   % 1 = 게이트 구간에서 /tp/gate (카메라·라이다 통로) 를 따라감, 0 = 알려진 좌표 LOS 만
G.T_gate_hold = 0.5;     % /tp/gate 가 끊겨도 마지막 침로를 유지하는 시간 [s] (피지카 judgment plan_hold_s)
G.rd      = R_orbit; % 선회 반경 [m]
G.pc      = 0.4;     % 벡터필드 모양 계수 (부호는 buoy_dir 로 줌)
% 2c 탐색 (11-30 사용자 설계): 부표를 카메라 한가운데 두고 옆걸음으로 돎. 0 이면 예전 벡터필드 선회
G.orbit_style = 1;
G.V_sway  = 1.0;     % 옆걸음 접선 속력 [m/s] (11-30 시간 단축: 0.5 -> 0.8 -> 1.0)
G.a_sway  = 0.2;     % 접선 속력 램프 [m/s^2] (11-30: 0.1 -> 0.2)
G.k_rad   = 0.8;     % 반경 오차 -> 앞뒤 속도 [1/s] (11-30: 0.4 -> 0.8. 0.8 m/s 로 돌면 가제보에서 0.6 m 바깥으로 밀림)
G.U_rad   = 0.4;     % 반경 보정 속도 상한 [m/s] (11-30: 0.3 -> 0.4)
G.ki_rad  = 0.15;    % 반경 오차 적분 이득 [1/s^2] (11-30)
G.psi_go  = 30*pi/180;   % 부표 방위 오차가 이보다 크면 옆으로 안 가고 먼저 돌아봄 (절반 안이면 전속) [rad]
G.ki_h    = 0.5;     % 선수 뒤처짐 적분 이득 [1/s]
G.lead_max = 25*pi/180;  % 앞당김 상한 [rad]
G.a_buoy  = 0.1;     % 인지한 부표 중심으로 당기는 비율 (스텝당, 20 Hz -> 시정수 약 0.5 s)
G.N_col   = 5;       % 이만큼 같은 색을 보면 그 색 규정으로 방향을 정함
G.col_dir = [+1 +1 -1];  % 색(빨강 초록 노랑) -> 방향 (규정 5.2(6))
G.R_assoc = 6.0;     % 관측을 k 번째 부표로 받아들이는 거리 (알려진 좌표에서) [m]
G.T_buoy_hold = 0.5; % /tp/buoys 가 끊겨도 마지막 관측을 쓰는 시간 [s]
% 항로추종: 출발선 → 게이트 중심 6 개 → 6번 게이트 5 m 뒤
G.gate_path = enu2ned([enu.start; [enu.gate_x(:) enu.gate_y(:)]; -2.6 6.5]);
G.gate_xn   = enu.gate_y(:);                           % 게이트선 북 좌표 (통과 판정)
% 위치유지점은 부표 한가운데가 아니라 옆 3 m (부표가 실물이라 한가운데면 올라탐. 오프라인 첫 주행에서 확인)
%   채점은 부표 중심 5 m 안 → 판정 반경 R_hold 0.9 m 로 WP2 최대 4.9 m
%   WP2 는 도착 뒤 서향으로 제자리 회전 → 선체 끝이 반지름 2.74 m 를 휩씀. 3 m 면 0.14 m 까지 붙어서 4 m 로
G.wp1 = enu2ned([-3.0  10.0]);  G.psi_wp1 = 0;         % WP1 서쪽 3 m, 북향 (도크를 바라봄. 게이트에서 북향으로 와서 회전 없음)
G.wp2 = enu2ned([-20.0 -10.0]); G.psi_wp2 = psi_W;     % WP2 북쪽 4 m, 서향 (장애물 구간을 바라봄)
G.wp2_turn = 1;      % 1 = WP2 에서 서향으로 돌려 세움, 0 = 들어온 방향 그대로 (11-30 시험: 0 은 시간 그대로, Avoid 출발 때 WP2 부표에 닿아 버림)
enu.dock_look = [0.0, 17.0];                           % 표식에서 약 12.8 m (모양 판정 12 m 근처)
G.look = enu2ned(enu.dock_look);
G.appr  = enu2ned([enu.bay_x(:), 19.0*ones(3,1)]);     % 옆걸음 시작점 (선체 북쪽 끝이 입구에서 2.3 m)
G.inbay = enu2ned([enu.bay_x(:), 25.5*ones(3,1)]);     % 베이 안 정지점 (입구·뒷벽 모두 약 1.8~2.8 m 여유)
G.psi_dock = psi_W;                                    % 도킹 중 서향 → 우현이 북(베이 쪽)
G.buoy = enu2ned(enu.buoy);  G.dir = buoy_dir;
G.via_dock = enu2ned([-16 19]);                        % 도크에서 빨강으로 갈 때 서쪽 벽 모서리(-13.2, 22.5)를 피하는 경유점
% 선회를 끝낼 때 다음 목표 쪽으로 빠져나갈 수 있어야 함 (부표를 가로지르지 않게): 빨강->초록->노랑->WP2
G.orbit_next = [G.buoy(2,:); G.buoy(3,:); G.wp2];
% 장애물 구간 1단계 경로: 통로 중심(북 통로 -16.8, 남 통로 -37.2)을 지나 열 사이 중앙선에서 꺾음
%   11-30 시간 단축: 통로 중심(동 -34·-44·-54·-64)과 열 사이 중앙선(동 -39·-49·-59)을 직각으로 잇던 것을
%   통로 안에서 모서리를 깎아 이음. 길이 119 -> 101 m, 중심선-장애물 최소 3.08 m 그대로 (선체 반폭 빼면 1.85 m)
G.avoid_path = enu2ned([-20 -10; -30 -15; -34 -17; -39 -21; -39 -32; -44 -36.6; -49 -32; -49 -21; ...
                        -54 -17; -59 -21; -59 -32; -64 -36.6; -70 -39; -76 -39]);
% 2b: W09 회피기가 붙었을 때 쓰는 굵은 경유점. 차단벽 끝 통로마다 하나 (벽 동 -34·-54 는 북 통로, -44·-64 는 남 통로)
%   사이의 돔·벽 끝은 VFH 가 피함. 회피기가 안 붙었으면(오프라인판) 위의 avoid_path 를 그대로 씀
G.avoid_coarse = enu2ned([-20 -14; -30 -15; -34 -16.8; -44 -37.2; -54 -16.8; -64 -37.2; -70 -39; -76 -39]);
G.avoid_fine = 1;              % 1 = 회피기 목표를 통로 중심선 경유점(avoid_path)으로 (11-30 시간 단축), 0 = 굵은 경유점
G.fence_n = [-46 -8];          % 가상경계선 북 좌표 (넘으면 실격). 동 -70~-30 구간에서만
G.fence_e = [-70 -30];
G.fence_guard = 2.0;           % 경계선까지 이보다 가까우면 바깥쪽 침로 성분을 막음 [m]
G.chi_rate = 25*pi/180;        % 침로 기준값 변화율 상한 [rad/s] (인지·회피↔LOS 전환 때 계단 방지)
G.T_oa = 0.5;                  % /vfh/command 를 이 시간 넘게 못 받으면 LOS 로 (W09 oa_timeout)
G.fin_yn = enu.fin_x;                                  % 종료선 (동 좌표 = y_n)
% 판정
G.R_hold = 0.9;  G.V_hold = V_hold;  G.T_hold = T_hold;
G.V_latch = 0.15;    % 위치유지: 정지점 R_hold 안에서 이보다 느려지면 그 자리를 정지점으로 붙잡음 [m/s] (11-30)
G.psi_tol = 2*pi/180;  G.U_align = U_align;            % 옆걸음 전 정렬은 2° (B3 문턱 5° 에 여유. 5° 로 두면 오프라인 4.92°)
G.R_pt = 1.0;  G.R_pt_go = 1.5;                       % 도착 판정 반경 (정밀 / 이동)
%% 도킹 지정 표식 (2d, 11-30 사용자 결정: 시작 파라미터로 받음. 현장에서 지정되면 Run 전에 이 줄만 바꿈)
%   색: red green blue yellow orange / 모양: triangle circle square.  월드: 서 파랑 네모, 가운데 초록 원형, 동 빨강 삼각형
dock_target = {'green', 'circle'};
%  가산 F1 (12-02): 출발 전 자연어 임무 지시. mission_order.txt 가 비어 있으면 위 값 그대로
%  LLM(로컬 Ollama)이 없으면 규칙 파서로 읽음. 주행 중 지시는 GCS 의 LLM 띠
llm_live = false;    % GCS 주행 중 LLM 지시를 켠 채 시작할지 (채점 주행은 false: 주행 중 수동 개입은 실격 조항). GCS 버튼으로도 켜고 끔
                     % false 면 지시를 읽은 뒤 LLM 을 메모리에서 내림. 주행 중 지시를 쓸 거면 true 로 두고 setup
mission = tp_mission_order(fullfile(root, 'mission_order.txt'), dock_target, llm_live);
dock_target = mission.dock_target;
if mission.start_seg >= 0 && ~(exist('Start_seg_keep', 'var') && Start_seg_keep), Start_seg = mission.start_seg; end
G.dock_color = find(strcmp(dock_target{1}, {'red','green','blue','yellow','orange'}));
G.dock_shape = find(strcmp(dock_target{2}, {'triangle','circle','square'}));
assert(~isempty(G.dock_color) && ~isempty(G.dock_shape), 'dock_target 철자 확인: %s %s', dock_target{:});
G.plate_xn = 29.38;          % 표식 판 북 좌표 (= NED x) [m]. 베이 선택 때 방위 광선을 이 선과 만나게 함
G.bay_e = enu.bay_x;         % 베이 중심 동 좌표 (= NED y)
G.N_bay = N_conf;
G.T_bay_fb = 15;     % 관측점에서 이 시간 [s] 동안 지정 표식을 못 보면 G.bay_fixed 로 감 (오프라인판은 늘 이 길)
G.bay_fixed = 2;     % 인지가 없을 때 쓰는 베이 (2 = 가운데)
G.wp1_buoy = enu2ned(enu.wp1);   % WP1 부표 (실물). DockApproach 직선이 이 근처를 지나면 돌아감
G.R_clear = 3.5;     % 부표 중심에서 이 거리 안을 지나는 직선은 피함 (선체 반길이 2.45 + 부표 + 여유) [m]
G.R_exit  = 4.2;     % 선회를 끝내고 나갈 때 직선이 부표에서 떨어져야 할 거리 [m] (11-30: 3.5 로는 나가며 선체-부표 0.36 m)
G.via4_n = 15.0;     % 돌아갈 때 경유점 북 좌표 (부표 북쪽 5 m) [m]
G.Ts = Ts_ctrl;

%% 가산 F4: 위치유지 residual RL (rl/README 는 docs/f4_rl.md)
%  Hold 모드(HoldWP1·HoldWP2) 에서 목표점 R_on 안일 때만 PID 출력에 보정력을 더함. 기본 켬
%  GCS [RL] 버튼으로 끄면 ai_flags 비트 4(값 8) 가 켜져 PID 단독. 가중치 파일이 없으면 저절로 PID 단독
addpath(fullfile(root, 'rl'));
G.use_rl   = 1;      % 0 = 늘 PID 단독 (비교 실험용)
G.R_on     = 2.0;    % 목표점에서 이 안일 때만 개입 [m]
G.res_max  = 60;     % 북·동 보정력 한계 [N]. 학습은 150 N 으로 했고 배치 때 60 N 으로 묶음 (12-09: 150 N 은 추진기 지연에서 떨림)
G.Ts_agent = 0.1;    % 정책 주기 [s]
G.tau_int  = 10;     % 관측에 넣는 새는 적분 시정수 [s]
G.psi_off  = 5*pi/180;  % 안전 감시: 선수 오차가 이보다 크거나
G.r_off    = 0.1;    %            |r| 이 이보다 크면 [rad/s]
%   12-09: 15°·0.15 로 풀면 외란 월드에서 개입이 46 % 로 늘며 선수 진동(16.6°, RMS 0.53 m) -> 5°·0.1 로 둠
G.T_off    = 3;      %            이 시간 [s] 동안 residual 을 끄고 PID 만
G.tau_res  = 0.5;    % 정책 출력 저역필터 시정수 [s] (학습 환경과 같게, rl/rl_hold_params.m)
f4f = fullfile(root, 'data', 'f4_policy.mat');
if exist(f4f, 'file')
    F4W = getfield(load(f4f), 'W');
else
    F4W = struct('W1', zeros(64, 6), 'b1', zeros(64, 1), 'W2', zeros(64), 'b2', zeros(64, 1), ...
                 'W3', zeros(2, 64), 'b3', zeros(2, 1));
    G.use_rl = 0;
    warning('tp:f4', 'data/f4_policy.mat 이 없어 F4 residual 을 끔 (PID 단독)');
end

fprintf('setup 완료: ROS_DOMAIN_ID=%s, Ts_ctrl=%.2f s\n', getenv('ROS_DOMAIN_ID'), Ts_ctrl);
