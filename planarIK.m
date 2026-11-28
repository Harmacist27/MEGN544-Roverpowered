% planarIK: Returns the joint angles required to reach the desired
% transformation for the arm.
%
% [th1, th3, th4, reachable] = planarIK(P_planar, th_last)
% 
% th1 - th4 = joint angles according to the robot's encoders. These are
% real scalar values if th_last is provided, and are 8x1 vectors if th_last
% is not provided (one for each possible solution). Note, there is no th2
% because this joint is static.
% reachable = true if transform can be achieved, false if otherwise
% 
% P_planar = desired planar end-effector location, rotation handled by
% robotic base
% th_last = 6x1 vector of last set of thetas used to select a specific
% solution. If th_last is not provided, then all possibilities are
% provided, otherwise return the closest solution to th_last.
%
% This solves the IK directly, and is much computationally faster than
% dhInvKine.m which solves iteratively on each step
%
% Jack Saussy
% 10899349
% ROBO 554
% 11/9/2026

function [th1, th3, th4, reachable] = planarIK(link_list, P_planar, th_last)

%% Symbolic Inverse Kinematics derivation for the 3-DOF planar sub-arm
% DH table:
%   Link 1:              a=0,  d=0,  al=-90, theta = th1 (*)
%   Link 2 (fixed bend): a=a2, d=d2, al=+90, theta = 0
%   Link 3:              a=a3, d=0,  al=0,   theta = th3 (*)
%   Link 4:              a=a4, d=0,  al=0,   theta = th4 (*)
%
% Target: end-effector position (Px,Py) and orientation phi = theta(1)+theta(3)+theta(4)
% in the arm's working plane. (theta(1)_base, the eliminated yaw joint, is
% recovered afterward via atan2(Py_world,Px_world) -- not part of this derivation.)

%% recover arm geometry
a = [link_list.a];
d = [link_list.d];
os = [link_list.offset]';

%% wrist point (back off the last link a(4) along phi
Px = P_planar(1);
Py = P_planar(2);
phi = P_planar(3);

Pwx = Px - a(4)*cos(phi);
Pwy = Py - a(4)*sin(phi);

%% check if reachable
L1   = sqrt(a(2)^2 + d(2)^2);
beta = atan2(d(2), a(2));

cos_arg = ((Pwx^2+Pwy^2) - L1^2 - a(3)^2) / (2*a(3)*L1);

if cos_arg <= 1 && cos_arg >= -1
    reachable = true;
else
    reachable = false;
end

%% solve theta(3) 
% O3 = R( th1 ) * [a2 + a3*c(th3)
%      d2 + a3*s(th3)
% so |O3| depends only on th3:
%   Pwx^2+Pwy^2 = ( a2 + a3*c(th3) )^2 + ( d2 + a3*s(th3) )^2
%               = a2^2 + d2^2 + a3^2 + 2*a3*( a2*c( th3) + d2*s(th3) )
%               = L1^2 + a3^2 + 2*a3 *L1*c( th3 - beta )

cos_arg = max(min(cos_arg, 1), -1); % clamp after reachable has been determined

th3(1) = beta + acos(cos_arg); % branch 1 ("elbow" configuration A)
th3(2) = beta - acos(cos_arg); % branch 2 ("elbow" configuration B)

%% solve theta(1) from the wrist-point direction
th1_of = @(th3) atan2(Pwy,Pwx) - atan2(a(3)*sin(th3)+d(2), a(2)+a(3)*cos(th3));

th1(1) = th1_of(th3(1));
th1(2) = th1_of(th3(2));

%% solve theta(4) from the orientation constraint
th4_of = @(th1, th3) phi - th1 - th3;

th4(1) = th4_of(th1(1), th3(1));
th4(2) = th4_of(th1(2), th3(2));

%% Display closed-form symbolic solutions
%{
disp('=== Solution branch 1 ===');
disp('theta(3) ='); pretty(simplify(th3(1)))
disp('theta(1) ='); pretty(simplify(th1(1)))
disp('theta(4) ='); pretty(simplify(th4(1)))

disp('=== Solution branch 2 ===');
disp('theta(3) ='); pretty(simplify(th3(2)))
disp('theta(1) ='); pretty(simplify(th1(1)))
disp('theta(4) ='); pretty(simplify(th4(4)))
%}

%% Select solution set

sols = [th1', zeros(2,1), th3', th4'];

sols_arm = sols + os';

if exist('th_last', 'var')
    diff = sols_arm - th_last';
    distances = abs(wrapToPi(diff));
    scores = sum(distances, 2);
    [~, idx] = min(scores);
    th_new = th_last' + wrapToPi(sols_arm(idx, :) - th_last');

    th1 = th_new(1);
    th3 = th_new(3);
    th4 = th_new(4);
else
    th_new = sols_arm;
    th1 = th_new(:,1);
    th3 = th_new(:,3);
    th4 = th_new(:,4);
end

end


