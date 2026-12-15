% ArmParams: Sets up every workspace variable the arm models need.
% Called from the InitFcn of ArmController (and later the rover model)

%% Geometry and Mass Properties
ArmGeometry % creates link_list

% Change this to desired target
P_planar = [0.30; -0.20; -pi/2]; % [x, y, phi]

%% Controller Gains
% PD + gravity comp: torque gains, tuned per joint from M's diagonal
% (wn = 10, zeta = 1)
Kp  = [1.6; 0.10; 0.02]; % N*m/rad
Kd  = [0.32; 0.020; 0.004]; % N*m*s/rad

% Computed torque; acceleration gains, the same for every joint
Kp_ct = 100*ones(3, 1); % 1/s^2
Kd_ct = 20*ones(3, 1); % 1/s

q_arm_init = zeros(3,1);
qd_arm_init = zeros(3,1);

T_arm = 2;

[th1, th3, th4, reachable] = planarIK(link_list, P_planar, q_arm_init);
P_grab = [th1; th3; th4];