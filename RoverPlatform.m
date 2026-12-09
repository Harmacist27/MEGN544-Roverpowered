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
test_voltage = 5; % V
test_theta_dot_des = 10; % rad/s
step_time = 1; % s

% Rover Parameters
b_rover = .24; % Track Width (m)
r_w = .0425; % Wheel Radius (m)

% Test rover platform
test_Vl = 12;
test_Vr = 12;
vf_op = (10 + 10)*r_w/2;
phi_op = 0;
A_test = [A_motor, zeros(2,7);
    zeros(2,2), A_motor, zeros(2,5);
    -1/b_rover, 0, 1/b_rover, 0, vf_op/b_rover, zeros(1,4);
    0, 0, 0, 0, 0, 1, Ts, 0, 0;
    r_w*cos(phi_op)/2, 0, r_w*cos(phi_op)/2, 0, -sin(phi_op)*vf_op, zeros(1,4); 
    0, 0, 0, 0, 0, 0, 0, 1, Ts;
    r_w*sin(phi_op)/2, 0, r_w*sin(phi_op)/2, 0, cos(phi_op)*vf_op, zeros(1,4);
    ];
B_test = [B_motor, zeros(2,1);
    zeros(2,1), B_motor;
    zeros(5,2)];
C_test = [1, zeros(1,8);
    zeros(1,2), 1, zeros(1,6);
    zeros(5,4), eye(5)];
D_test = zeros(7,2);



% Rover Control
% Pick gains for different operating points
% K is set up to store all controller gains and necessary operating points
% Each K_i is a 2x9 matrix 
% the last row stores a vector with q_op
K = zeros(12,9);
for n = 0:1:3
    % State operating point
    theta_dot_l_op = 26;
    i_l_op = 0;
    theta_dot_r_op = 26;
    i_r_op = 0;
    phi_op = n*pi/2;
    x_op = 0;
    vx_op = (r_w*cos(phi_op)*theta_dot_l_op + r_w*cos(phi_op)*theta_dot_r_op)/2;
    y_op = 0;
    vy_op = (r_w*sin(phi_op)*theta_dot_l_op + r_w*sin(phi_op)*theta_dot_r_op)/2;
    

    q_op = [theta_dot_l_op; i_l_op; theta_dot_r_op; i_r_op; phi_op; x_op; vx_op; y_op; vy_op];

    % Input operating point
    Vl_op = 0;
    Vr_op = 0;
    u_op = [Vl_op; Vr_op];

    % Output operating point
    p_op = [theta_dot_l_op; theta_dot_r_op;  phi_op; x_op; vx_op; y_op; vy_op];

    % Forward Velocity Operating Point
    vf_op = (theta_dot_l_op + theta_dot_r_op)*r_w/2;

    % Linearized system
    A_op = [A_motor, zeros(2,7);
            zeros(2,2), A_motor, zeros(2,5);
            -1/b_rover, 0, 1/b_rover, 0, vf_op/b_rover, zeros(1,4);
            0, 0, 0, 0, 0, 1, Ts, 0, 0;
            r_w*cos(phi_op)/2, 0, r_w*cos(phi_op)/2, 0, -sin(phi_op)*vf_op, zeros(1,4); 
            0, 0, 0, 0, 0, 0, 0, 1, Ts;
            r_w*sin(phi_op)/2, 0, r_w*sin(phi_op)/2, 0, cos(phi_op)*vf_op, zeros(1,4);
            ];
    B_op = [B_motor, zeros(2,1);
            zeros(2,1), B_motor;
            zeros(5,2)];
    C_op = [1, zeros(1,8);
            zeros(1,2), 1, zeros(1,6);
            zeros(5,4), eye(5)];
    D_op = zeros(7,2);
    sys = ss(A_op, B_op, C_op, D_op, Ts);

    % Optimal control
    % Philosophy: 
    %   Control x,y, and phi. 
    %   Low cost on vx, vy, theta_dot_L/R, and i_L/R
    %   Low cost for controller effort
    Q = diag([.1, .1, .1, .1, 1, 1, .1, 1, .1]);
    R = diag([.1 .1]);
    K_curr = dlqr(A_op, B_op, Q, R);
    K(3*n+1:3*n+2,1:9) = K_curr;
    K(3*n+3, 1:9) = q_op';
end

% Path: Rigid Figure 8
run_time = 10;
t = linspace(0, run_time, run_time*1000);
q1_ref = zeros(size(t)); % theta_dot_l
q2_ref = zeros(size(t)); % i_l
q3_ref = zeros(size(t)); % theta_dot_r
q4_ref = zeros(size(t)); % i_r
q5_ref = zeros(size(t)); % phi
q6_ref = zeros(size(t)); % x
q7_ref = zeros(size(t)); % vx
q8_ref = zeros(size(t)); % y
q9_ref = zeros(size(t)); % vy
for i = 2:length(t)
    currentTime = t(i);
    dt = t(i)-t(i-1);
    if currentTime < 2
        q6_ref(i) = q6_ref(i-1) + dt;
        q8_ref(i) = q8_ref(i-1) + dt;
        q5_ref(i) = pi/4;
    elseif currentTime < 5
        q6_ref(i) = q6_ref(i-1)+dt;
        q8_ref(i) = q8_ref(i-1);
        q5_ref(i) = 0;
    elseif currentTime < 7
        q6_ref(i) = q6_ref(i-1)+dt;
        q8_ref(i) = q8_ref(i-1)-dt;
        q5_ref(i) = -pi/4;
    elseif currentTime < 10
        q6_ref(i) = q6_ref(i-1);
        q8_ref(i) = q8_ref(i-1)-dt;
        q5_ref(i) = -pi/2;
    elseif currentTime < 12
        q6_ref(i) = q6_ref(i-1)-dt;
        q8_ref(i) = q8_ref(i-1)-dt;
        q5_ref(i) = -3*pi/4;
    elseif currentTime < 15
        q6_ref(i) = q6_ref(i-1)-dt;
        q8_ref(i) = q8_ref(i-1);
        q5_ref(i) = -pi;
    elseif currentTime < 17
        q6_ref(i) = q6_ref(i-1)-dt;
        q8_ref(i) = q8_ref(i-1)+dt;
        q5_ref(i) = -5*pi/4;
    elseif currentTime < 20
        q6_ref(i) = q6_ref(i-1);
        q8_ref(i) = q8_ref(i-1)+dt;
        q5_ref(i) = -3*pi/2;
    elseif currentTime < 22
        q6_ref(i) = q6_ref(i-1)-dt;
        q8_ref(i) = q8_ref(i-1)+dt;
        q5_ref(i) = -5*pi/4;
    elseif currentTime < 25
        q6_ref(i) = q6_ref(i-1)-dt;
        q8_ref(i) = q8_ref(i-1);
        q5_ref(i) = -pi;
    elseif currentTime < 27
        q6_ref(i) = q6_ref(i-1)-dt;
        q8_ref(i) = q8_ref(i-1)-dt;
        q5_ref(i) = -3*pi/4;
    elseif currentTime < 30
        q6_ref(i) = q6_ref(i-1);
        q8_ref(i) = q8_ref(i-1)-dt;
        q5_ref(i) = -pi/2;
    elseif currentTime < 32
        q6_ref(i) = q6_ref(i-1)+dt;
        q8_ref(i) = q8_ref(i-1)-dt;
        q5_ref(i) = -pi/4;
    elseif currentTime < 35
        q6_ref(i) = q6_ref(i-1)+dt;
        q8_ref(i) = q8_ref(i-1);
        q5_ref(i) = 0;
    elseif currentTime < 37
        q6_ref(i) = q6_ref(i-1)+dt;
        q8_ref(i) = q8_ref(i-1)+dt;
        q5_ref(i) = pi/4;
    elseif currentTime < 40
        q6_ref(i) = q6_ref(i-1);
        q8_ref(i) = q8_ref(i-1)+dt;
        q5_ref(i) = pi/2;
    else
        q6_ref(i) = q6_ref(i-1);
        q8_ref(i) = q8_ref(i-1);
        q5_ref(i) = q5_ref(i-1);
    end
end

q_ref = [t', q1_ref', q2_ref', q3_ref', q4_ref', q5_ref', q6_ref', q7_ref', q8_ref', q9_ref'];


% Run Simulink Model
open RoverPlatformControl.slx;
set_param('RoverPlatformControl', 'StopTime', string(run_time));
run 'RoverPlatformControl.slx'
open_system('RoverPlatformControl');
out = sim('RoverPlatformControl');

% Plotting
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
legend("q1", "q2", "q3", "q4", "q5", "q6", "q7", "q8", "q9", ...
    "q1", "q2", "q3", "q4", "q5", "q6", "q7", "q8", "q9")
hold off

% Reference Tracking of x, y, phi
figure(4)
hold on;
plot(out.q_ref.Time, out.q_ref.Data(:,6), "b--", "LineWidth", 2)
plot(out.q_ref.Time, out.q_ref.Data(:,8), "r--", "LineWidth", 2)
plot(out.q_ref.Time, out.q_ref.Data(:,5), "g--", "LineWidth", 2)
plot(out.q.Time, out.q.Data(:,6), "b", "LineWidth", 2)
plot(out.q.Time, out.q.Data(:,8), "r", "LineWidth", 2)
plot(out.q.Time, out.q.Data(:,5), "g", "LineWidth", 2)
title("Reference Tracking")
xlabel("Time (s)")
ylabel("Reference")
legend("x_r_e_f (m)", "y_r_e_f (m)", "phi_r_e_f (rad)", "x_a_c_t (m)", "y_a_c_t (m)", "phi_a_c_t (rad)")
hold off 
%% Animation
Animate = 0;
if Animate == 1
    figure(3)
    hold on

    % Plot reference path
    plot(out.q_ref.Data(:,6),out.q_ref.Data(:,8), "b--", "LineWidth", 2, 'DisplayName', 'Reference Path')
    % Plot car location
    path = plot(out.q.Data(1,6), out.q.Data(1,8), 'LineWidth', 2, 'Color', 'r', 'DisplayName', 'Car Path');
    % Add a body and orientation for the car
    carBody = plot(out.q.Data(1,6), out.q.Data(1,8), 'ro', 'MarkerSize', 10, 'MarkerFaceColor', 'r', 'DisplayName', 'Car');
    set(carBody, 'XData', out.q.Data(1,6), 'YData', out.q.Data(1,8));
    orientation = quiver(out.q.Data(1,6), out.q.Data(1,8), 0, 0, 0, 'Color', 'r', 'LineWidth', 2, 'MaxHeadSize', 2, 'DisplayName', 'Heading');

    % Plot settings
    grid on;
    xlabel('x (m)'); 
    ylabel('y (m)');
    title('Path Tracking Animation');
    legend('Location', 'northeastoutside');
    axis([-8 8 -6 3]);

    % Animation Loop
    for k = 2:length(out.q.Data(:,1))
        % Draw the line (needs 1 up to current index)
        set(path, 'XData', out.q.Data(1:k,6), 'YData', out.q.Data(1:k,8));

        % Move the robot body (just uses current index)
        set(carBody, 'XData', out.q.Data(k,6), 'YData', out.q.Data(k,8));

        % Show the robot's orientation (just uses current index)
        current_heading = out.q.Data(k,5);
        u = cos(current_heading); 
        v = sin(current_heading);
        set(orientation, 'XData', out.q.Data(k,6), 'YData', out.q.Data(k,8), 'UData', u * 0.5, 'VData', v * 0.5);

        drawnow;
    end
    hold off;
end
