% velocityAccelJacobian: Returns the velocity Jacobian of the manipulator
% given an array of links created by createLink function and the current 
% joint variables.
% 
% function [Jv, Jvdot] = velocityJacobian(linkList, paramList, paramRateList)
% 
% Jv = manipulator velocity Jacobian (6 x N)
% Jvdot = time derivative of the velocity Jacobian (6 x N)
% 
% linkList = list of link structure of a, d, alpha, theta, offset, com, 
% mass, inertia for N joints
% paramList = current theta or d values for the joints, according to the
% robot's encoders (N x 1 array)
% paramRateList = the current theta-dot and d-dot values for the joints (N
% x 1 array)
%
% Jack Saussy
% 10899349
% ROBO 554
% 11/10/2026

function [Jv, Jvdot] = velocityJacobian(linkList, paramList, paramRateList)

N = size(linkList', 1); % number of joints

%% Initialize (first pass)
T = eye(4);

d_list = zeros(3, N);
z_list = zeros(3, N);
w_list = zeros(3, N+1);
ddot_list = zeros(3, N+1);

w_total = [0; 0; 0]; % base angular velocity (0 for fixed base, nonzero for mobile manipulator)
v_total = [0; 0; 0];

num_static = 0;

%% First pass: build d_list, z_list, w_list, v_total, update T


for i = 1:N

    d_list(:, i) = T(1:3, 4);
    z_list(:, i) = T(1:3, 3);
    ddot_list(:, i) = v_total; % now holds ^0v_{0,N}
    w_list(:, i) = w_total; 

    if linkList(i).isRotary == 1 % revolute, only d_i defined by linkList
        theta_i = paramList(i-num_static) - linkList(i).offset;
        d_i = linkList(i).d;
        if exist('paramRateList', 'var')
            w_total = w_total + paramRateList(i-num_static) * z_list(:, i);
        end
    elseif linkList(i).isRotary == 0 % prismatic, only theta_i defined by linkList
        theta_i = linkList(i).theta;
        d_i = paramList(i-num_static) - linkList(i).offset;
    else % static case, both d_i and theta_i defined by linkList
        theta_i = linkList(i).theta;
        d_i = linkList(i).d;
        num_static = num_static + 1;
    end
    T_this = dhTransform(linkList(i).a, d_i, linkList(i).alpha, theta_i); % ^{i-1}T_i

    % v_{0,i} = v_{0,i-1} + w_{0,i} x d_{i,i+1}
    v_total = v_total + cross(w_total, T(1:3,1:3) * T_this(1:3,4)); 

    if linkList(i).isRotary == 0 && exist('paramRateList', 'var')
        v_total = v_total + paramRateList(i-num_static) * z_list(:, i);
    end

    T = T * T_this; % now holds ^0T_i
end

%% Initialize (second pass)

Jv    = zeros(6, N);
Jvdot = zeros(6, N);

d_total = T(1:3, 4); % after loop, T = ^0T_N (full end-Effector transform)

%% Second pass: assemble Jacobian and its derivative columns

for i = 1:N

    if linkList(i).isRotary == 1 % rotary case
        Jv(:, i) = [cross(z_list(:, i), d_total - d_list(:, i)); ...
            z_list(:, i)];
    elseif linkList(i).isRotary == 0 % prismatic case
        Jv(:, i) = [z_list(:, i); ...
            zeros(3, 1)];
    else % fixed case
        Jv(:, i) = zeros(6, 1);
    end
    if exist('paramRateList', 'var')
        if linkList(i).isRotary == 1 % rotary case 
            Jvdot(:, i) = [cross(cross(w_list(:, i), z_list(:, i)), d_total - d_list(:, i)) ...
                + cross(z_list(:, i), v_total - ddot_list(:, i)); ...
                cross(w_list(:, i), z_list(:, i))];
        elseif linkList(i).isRotary == 0 % rotary case
            Jvdot(:, i) = [cross(w_list(:, i), z_list(:, i)); ...
                zeros(3, 1)];
        else % static case
            Jvdot(:, i) = zeros(6, 1);
        end
    end
end

if exist('paramRateList', 'var') == 0
    Jvdot = [];
end

end