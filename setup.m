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
T_hold   = 6.0;    % 연속 유지 시간 [s]       (채점 5 s)
R_orbit  = 5.0;    % 탐색 선회 반경 [m]
psi_tol  = 5;      % 도킹 정렬 자세오차 [deg]
U_align  = 0.20;   % 도킹 정렬 전진속력 [m/s] (채점 0.25 m/s)
N_conf   = 10;     % 베이 판정 연속 횟수

%% 상태 타임아웃 [s] (안전장치. 1단계 실측 뒤 조정)
%  타임아웃은 구간(바깥 상자) 단위로 걸고, 탐색만 부표마다 검.
%  구간 안 어디서 멈췄는지는 mode 로그로 보임. 넘기면 fail 비트를 세우고 다음 구간으로 감
To_Gate  = 60;     % GateRun
To_Hold  = 60;     % HoldWP1, HoldWP2 각각
To_Dock  = 200;    % Dock 전체 (선택~빠져나옴)
To_SGo   = 60;     % 부표 하나로 가는 데
To_SOrb  = 90;     % 부표 하나를 도는 데
To_Avoid = 180;    % Avoid

%  fail 비트: GateRun 1, HoldWP1 2, Dock 4, Search 8, HoldWP2 16, Avoid 32

fprintf('setup 완료: ROS_DOMAIN_ID=%s, Ts_ctrl=%.2f s\n', getenv('ROS_DOMAIN_ID'), Ts_ctrl);
