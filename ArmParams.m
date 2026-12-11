% ArmParams: Sets up every workspace variable the arm models need.
% Called from the InitFcn of ArmController (and later the rover model)

%% Geometry and Mass Properties
ArmGeometry % creates link_list

% Change this to desired target
P_planar = [0.35; 0.15; 0.5]; % [x, y, phi]

%% Controller Gains
% PD + gravity comp: torque gains, tuned per joint from M's diagonal
% (wn = 10, zeta = 1)
Kp  = [1.6; 0.10; 0.02]; % N*m/rad
Kd  = [0.32; 0.020; 0.004]; % N*m*s/rad

% Computed torque; acceleration gains, the same for every joint
Kp_ct = 100*ones(3, 1); % 1/s^2
Kd_ct = 20*ones(3, 1); % 1/s

%% Trajectory: gripper waypoints: [t, x, y, phi] -> joint waypoints via IK
W = [0   0.475  0.03   0; % start: arm straight out (q = 0)
    2   0.30   0.20   pi/2; % reach up, gripper pointing up
    4   0.35  -0.05  -pi/4; % reach down/forward
    6   0.40   0.10   0]; % come back, gripper level
transPercent = 0.25;

traj_joint = zeros(size(W));
traj_joint(:,1) = W(:,1);
th = [0; 0; 0]; % must match the plant's initial q
for k = 1:size(W,1)
    [t1, t3, t4, ok] = planarIK(link_list, W(k,2:4)', th);
    assert(ok, 'Waypoint %d unreachable', k);
    th = [t1; t3; t4];
    traj_joint(k,2:4) = th';
end