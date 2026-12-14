%% Define Constants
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
test_Vr = 5;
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
    Q = diag([.001, .001, .001, .001, 1, 100, 100,]);
    R = diag([.1 .1]);
    K_curr = dlqr(A_op, B_op, Q, R);
    K(3*n+1:3*n+2,1:7) = K_curr;
    K(3*n+3, 1:7) = q_op';
end

% Path: Rigid Figure 8
run_time = 200;
t = linspace(0, run_time, run_time*1000);
q1_ref = zeros(size(t)); % theta_dot_l
q2_ref = zeros(size(t)); % i_l
q3_ref = zeros(size(t)); % theta_dot_r
q4_ref = zeros(size(t)); % i_r
q5_ref = zeros(size(t)); % phi
q6_ref = zeros(size(t)); % x
q7_ref = zeros(size(t)); % y
speed = 0.25;
for i = 2:length(t)
    currentTime = t(i);
    dt = t(i)-t(i-1);
    if currentTime < .05*run_time
        q6_ref(i) = q6_ref(i-1) + speed*dt;
        q7_ref(i) = q7_ref(i-1) + speed*dt;
        q5_ref(i) = pi/4;
    elseif currentTime < .125*run_time
        q6_ref(i) = q6_ref(i-1)+ speed*dt;
        q7_ref(i) = q7_ref(i-1);
        q5_ref(i) = 0;
    elseif currentTime < .175*run_time
        q6_ref(i) = q6_ref(i-1) + speed*dt;
        q7_ref(i) = q7_ref(i-1) - speed*dt;
        q5_ref(i) = -pi/4;
    elseif currentTime < .25*run_time
        q6_ref(i) = q6_ref(i-1);
        q7_ref(i) = q7_ref(i-1) - speed*dt;
        q5_ref(i) = -pi/2;
    elseif currentTime < .3*run_time
        q6_ref(i) = q6_ref(i-1) - speed*dt;
        q7_ref(i) = q7_ref(i-1) - speed*dt;
        q5_ref(i) = -3*pi/4;
    elseif currentTime < .375*run_time
        q6_ref(i) = q6_ref(i-1) - speed*dt;
        q7_ref(i) = q7_ref(i-1);
        q5_ref(i) = -pi;
    elseif currentTime < .425*run_time
        q6_ref(i) = q6_ref(i-1) - speed*dt;
        q7_ref(i) = q7_ref(i-1) + speed*dt;
        q5_ref(i) = -5*pi/4;
    elseif currentTime < .5*run_time
        q6_ref(i) = q6_ref(i-1);
        q7_ref(i) = q7_ref(i-1) + speed*dt;
        q5_ref(i) = -3*pi/2;
    elseif currentTime < .55*run_time
        q6_ref(i) = q6_ref(i-1) - speed*dt;
        q7_ref(i) = q7_ref(i-1) + speed*dt;
        q5_ref(i) = -5*pi/4;
    elseif currentTime < .625*run_time
        q6_ref(i) = q6_ref(i-1) - speed*dt;
        q7_ref(i) = q7_ref(i-1);
        q5_ref(i) = -pi;
    elseif currentTime < .675*run_time
        q6_ref(i) = q6_ref(i-1) - speed*dt;
        q7_ref(i) = q7_ref(i-1) - speed*dt;
        q5_ref(i) = -3*pi/4;
    elseif currentTime < .75*run_time
        q6_ref(i) = q6_ref(i-1);
        q7_ref(i) = q7_ref(i-1) - speed*dt;
        q5_ref(i) = -pi/2;
    elseif currentTime < .8*run_time
        q6_ref(i) = q6_ref(i-1) + speed*dt;
        q7_ref(i) = q7_ref(i-1) - speed*dt;
        q5_ref(i) = -pi/4;
    elseif currentTime < .875*run_time
        q6_ref(i) = q6_ref(i-1) + speed*dt;
        q7_ref(i) = q7_ref(i-1);
        q5_ref(i) = 0;
    elseif currentTime < .925*run_time
        q6_ref(i) = q6_ref(i-1) + speed*dt;
        q7_ref(i) = q7_ref(i-1) + speed*dt;
        q5_ref(i) = pi/4;
    elseif currentTime < run_time
        q6_ref(i) = q6_ref(i-1);
        q7_ref(i) = q7_ref(i-1) + speed*dt;
        q5_ref(i) = pi/2;
    else
        q6_ref(i) = q6_ref(i-1);
        q7_ref(i) = q7_ref(i-1);
        q5_ref(i) = q5_ref(i-1);
    end
end

q_ref = [t', q1_ref', q2_ref', q3_ref', q4_ref', q5_ref', q6_ref', q7_ref'];


%% Run Simulink Model
open RoverPlatformControl.slx;
set_param('RoverPlatformControl', 'StopTime', string(run_time));
run 'RoverPlatformControl.slx'
open_system('RoverPlatformControl');
out = sim('RoverPlatformControl');

%% Plotting
close all

% Plot Motor Step Response
figure(1)
clf
hold on
plot(out.test_motor_voltage, "b--", "LineWidth", 2)
plot(out.test_theta_dot, "r", "LineWidth", 2)
title("Motor Step Response")
xlabel("Time (s)")
ylabel("Voltage (V) / Angular Speed (rad/s)")
xlim([0 10])
ylim([0 20])
legend("Voltage", "Angular Speed")
hold off

% Plot Motor Controller Step Response
figure(2)
clf
hold on
plot(out.test_theta_dot_des, "b--", "LineWidth", 2)
plot(out.test_theta_dot_act, "r", "LineWidth", 2)
title("Motor Controller Step Response")
xlabel("Time (s)")
ylabel("Angular Speed (rad/s)")
legend("Desired Angular Speed", " Actual Angular Speed")
hold off

% Compare step response of nonlinear system to Linearized system
figure(3)
clf
hold on
plot(out.test_q, "--", "LineWidth", 2)
plot(out.test_q_lin, "-", "LineWidth", 2)
title("Rover Step Response")
xlabel("Time (s)")
ylabel("State Value")
legend("q1", "q2", "q3", "q4", "q5", "q6", "q7", ...
    "q1_l_i_n", "q2_l_i_n", "q3_l_i_n", "q4_l_i_n", "q5_l_i_n", "q6_l_i_n", "q7_l_i_n")
xlim([0 10])
hold off

% Reference Tracking of x, y, phi
figure(4)
hold on;
plot(out.q_ref.Time, out.q_ref.Data(:,6), "b--", "LineWidth", 2)
plot(out.q_ref.Time, out.q_ref.Data(:,7), "r--", "LineWidth", 2)
plot(out.q_ref.Time, out.q_ref.Data(:,5), "g--", "LineWidth", 2)
plot(out.q.Time, out.q.Data(:,6), "b", "LineWidth", 2)
plot(out.q.Time, out.q.Data(:,7), "r", "LineWidth", 2)
plot(out.q.Time, out.q.Data(:,5), "g", "LineWidth", 2)
title("Reference Tracking")
xlabel("Time (s)")
ylabel("Reference")
legend("x_r_e_f (m)", "y_r_e_f (m)", "phi_r_e_f (rad)", "x_a_c_t (m)", "y_a_c_t (m)", "phi_a_c_t (rad)")
hold off 

% Plot whole path tracking
figure(5)
hold on;
plot(out.q_ref.Data(:,6),out.q_ref.Data(:,7), "b--", "LineWidth", 2, 'DisplayName', 'Reference Path')
plot(out.q.Data(:,6), out.q.Data(:,7), 'LineWidth', 2, 'Color', 'r', 'DisplayName', 'Rover Path');
title("Reference Tracking")
xlabel("x (m)")
ylabel("y (m)")
legend()
hold off;

%% Plot Pose Error
pos_err = zeros(size(out.q.Data,1),1);
angle_err = zeros(size(out.q.Data,1),1);
for i = 1:size(out.q.Data,1)
    pos_err(i,1) = norm(out.q_ref.Data(i,6:7) - out.q.Data(i,6:7));
    angle_err(i,1) = abs(out.q_ref.Data(i,5) - out.q.Data(i,5));
    
end
figure(6)
hold on;
plot(out.q_ref.Time, pos_err, "b", "LineWidth", 2, 'DisplayName', '||pos_e_r_r_o_r||')
plot(out.q_ref.Time, angle_err, "r", "LineWidth", 2, 'DisplayName', 'angle_e_r_r_o_r' )
title("Pose Error")
xlabel("Time (s)")
ylabel("Error (m, rad)")
legend()
hold off;


%% Animation
Animate = 0;
if Animate == 1
    figure(7)
    hold on

    % Plot reference path
    ref = plot(out.q_ref.Data(1,6),out.q_ref.Data(1,7), "b--", "LineWidth", 2, 'DisplayName', 'Reference Path');
    % Plot car location
    path = plot(out.q.Data(1,6), out.q.Data(1,7), 'LineWidth', 2, 'Color', 'r', 'DisplayName', 'Rover Path');
    % Add a body and orientation for the car
    carBody = plot(out.q.Data(1,6), out.q.Data(1,7), 'ro', 'MarkerSize', 10, 'MarkerFaceColor', 'r', 'DisplayName', 'Rover');
    set(carBody, 'XData', out.q.Data(1,6), 'YData', out.q.Data(1,7));
    orientation = quiver(out.q.Data(1,6), out.q.Data(1,7), 0, 0, 0, 'Color', 'r', 'LineWidth', 2, 'MaxHeadSize', 2, 'DisplayName', 'Heading');
    arrow_size = 3;

    % Plot settings
    grid on;
    xlabel('x (m)'); 
    ylabel('y (m)');
    title('Path Tracking Animation');
    legend('Location', 'northeastoutside');
    axis([-40 40 -30 16]);

    % Animation Loop
    for k = 2:1000:length(out.q.Data(:,1)) % skip some samples for speed
        % Draw the reference (needs 1 up to current index)
        set(ref, 'XData', out.q_ref.Data(1:k,6), 'YData', out.q_ref.Data(1:k,7));
        % Draw the line (needs 1 up to current index)
        set(path, 'XData', out.q.Data(1:k,6), 'YData', out.q.Data(1:k,7));
        
        % Move the robot body (just uses current index)
        set(carBody, 'XData', out.q.Data(k,6), 'YData', out.q.Data(k,7));

        % Show the robot's orientation (just uses current index)
        current_heading = out.q.Data(k,5);
        u = cos(current_heading); 
        v = sin(current_heading);
        set(orientation, 'XData', out.q.Data(k,6), 'YData', out.q.Data(k,7), 'UData', u * arrow_size, 'VData', v * arrow_size);

        drawnow;
    end
    hold off;
end
