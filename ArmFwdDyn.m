% ArmFwdDyn: Calculates the forward dynamics of the rover arm, i.e. the
%   joint accelerations produced by a given set of joint torques. Uses
%   newtonEuler to build the mass matrix M(q) and the Coriolis/centripetal
%   + gravity vector C(q,qd)+G(q), then solves M*qdd = tau - (C+G).
%
% function qdd = ArmFwdDyn(link_list, q, qd, tau)
% 
% qdd = joint accelerations [th1dd; th3dd; th4dd] (3x1, rad/s^2)
% 
% link_list = 1x4 array of links, each created by createLink (includes 
%   static link 2)
% q = current joint angles [th1; th3; th4], moving joints only (3x1, rad)
% qd = current joint velocities [th1d; th3d; th4d] (3x1, rad/s)
% tau = torques applied by the joint actuators [tau1; tau3; tau4] (3x1, N*m)
%
% Jack Saussy
% 10899349
% ROBO 554
% 12/7/2026

function qdd = ArmFwdDyn(link_list, q, qd, tau)

% boundary condition structures
bc.base_angular_velocity = zeros(3,1);
bc.base_angular_acceleration = zeros(3,1);
bc.base_linear_acceleration = [0; 9.81; 0]; % gravity!
bc.distal_force = zeros(3,1);
bc.distal_torque = zeros(3,1);

bc0.base_angular_velocity = zeros(3,1);
bc0.base_angular_acceleration = zeros(3,1);
bc0.base_linear_acceleration = zeros(3,1);
bc0.distal_force = zeros(3,1);
bc0.distal_torque = zeros(3,1);

% Newton Euler
CG = newtonEuler(link_list, q, qd, zeros(3,1), bc);

M = zeros(3);

I3 = eye(3);

for k = 1:3
    e_k = I3(:,k);
    M(:,k) = newtonEuler(link_list, q, zeros(3,1), e_k, bc0);
end

qdd = M \ (tau - CG);

end