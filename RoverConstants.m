% Motor Constants
J_motor = 2.05e-3; % MOI
b_motor = 2.0e-3; % Dampening
K_motor = 0.0111; % EMF constant
R_motor = 3.29; % Internal resistance
L_motor = 3.3; % Internal inductance
A_motor = [-b_motor/J_motor, K_motor/J_motor;
           -K_motor/L_motor, -R_motor/L_motor];
B_motor = [0; 1/L_motor];
C_motor = [1, 0];
D_motor = 0;
motor_max_voltage = 12;

% Motor control constants
Kp_motor = 20; % Proportional //Good: 20
Ki_motor = 0.01; % Integral //Good: 0.1
Kd_motor = 3; % Derivative //Good: 2
Ts = 5e-4; %20kHz 

% Test Motor and Controller
test_voltage = 12; % V
test_theta_dot_des = 20; % rad/s
step_time = 1; % s

% Rover Parameters
b_rover = .24; % Track Width (m)
r_w = .0425; % Wheel Radius (m)

% Test rover platform
test_Vl = 12;
test_Vr = 12;
vf_op = (20 + 20)*r_w/2;
phi_op = 0;
% CT System Matrices
Ac_test = [A_motor, zeros(2,5);
    zeros(2,2), A_motor, zeros(2,3);
    -r_w/b_rover, 0, r_w/b_rover, 0, 0, 0, 0;
    r_w*cos(phi_op)/2, 0, r_w*cos(phi_op)/2, 0, -sin(phi_op)*vf_op, 0, 0;
    r_w*sin(phi_op)/2, 0, r_w*sin(phi_op)/2, 0,  cos(phi_op)*vf_op, 0, 0];
Bc_test = [B_motor, zeros(2,1);
    zeros(2,1), B_motor;
    zeros(3,2)];
Cc_test = eye(7);
Dc_test = zeros(7,2);

% Discretize Test System
sys_c = ss(Ac_test, Bc_test, Cc_test, Dc_test);
sys_d = c2d(sys_c, Ts, 'zoh');

A_test = sys_d.A;
B_test = sys_d.B;
C_test = sys_d.C;
D_test = sys_d.D;

% Rover Control
% Pick gains for different operating points
% K is set up to store all controller gains and necessary operating points
% Each K_i is a 2x7 matrix 
% the last row stores a vector with q_op
K = zeros(12,7);
for n = 0:1:3
    % State operating point
    theta_dot_l_op = 20;
    i_l_op = 0;
    theta_dot_r_op = 20;
    i_r_op = 0;
    phi_op = n*pi/2;
    x_op = 0;
    y_op = 0;
    

    q_op = [theta_dot_l_op; i_l_op; theta_dot_r_op; i_r_op; phi_op; x_op; y_op];

    % Input operating point
    Vl_op = 0;
    Vr_op = 0;
    u_op = [Vl_op; Vr_op];

    % Output operating point
    p_op = [theta_dot_l_op; theta_dot_r_op;  phi_op; x_op; y_op];

    % Forward Velocity Operating Point
    vf_op = (theta_dot_l_op + theta_dot_r_op)*r_w/2;

    % Linearized system
    % CT System Matrices
    Ac = [A_motor, zeros(2,5);
        zeros(2,2), A_motor, zeros(2,3);
        -r_w/b_rover, 0, r_w/b_rover, 0, 0, 0, 0;
        r_w*cos(phi_op)/2, 0, r_w*cos(phi_op)/2, 0, -sin(phi_op)*vf_op, 0, 0;
        r_w*sin(phi_op)/2, 0, r_w*sin(phi_op)/2, 0,  cos(phi_op)*vf_op, 0, 0];
    Bc = [B_motor, zeros(2,1);
        zeros(2,1), B_motor;
        zeros(3,2)];
    Cc = eye(7);
    Dc = zeros(7,2);

    % Discretize Linearized System
    sys_c = ss(Ac, Bc, Cc, Dc);
    sys_d = c2d(sys_c, Ts, 'zoh');

    A_op = sys_d.A;
    B_op = sys_d.B;
    C_op = sys_d.C;
    D_op = sys_d.D;

    % Optimal control
    % Philosophy: 
    %   Control x,y, and phi. 
    %   Low cost on theta_dot_L/R and i_L/R
    %   Low cost for controller effort
    Q = diag([.001, .001, .001, .001, 1, 10, 10,]);
    R = diag([.1 .1]);
    K_curr = dlqr(A_op, B_op, Q, R);
    K(3*n+1:3*n+2,1:7) = K_curr;
    K(3*n+3, 1:7) = q_op';
end