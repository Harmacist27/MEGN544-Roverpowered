% abbInvKine: Returns the joint angles required to reach the desired
% transformation for the ABB arm.
%
% [th1, th2, th3, th4, th5, th6, reachable] = abbInvKine(T_des, th_last)
% 
% th1 - th6 = joint angles according to the robot's encoders. These are
% real scalar values if th_last is provided, and are 8x1 vectors if th_last
% is not provided (one for each possible solution).
% reachable = true if transform can be achieved, false if otherwise
% 
% T_des = desired homogenous transform
% th_last = 6x1 vector of last set of thetas used to select a specific
% solution. If th_last is not provided, then all possibilities are
% provided, otherwise return the closest solution to th_last.
%
% Jack Saussy
% 10899349
% ROBO 554
% 11/9/2026

function [th1, th2, th3, th4, th5, th6, reachable] = abbInvKine(T_des, th_last)

% This was heavily borrowed from HW 5

a = [0; 0.27; 0.07; 0; 0; 0];
d = [0.29; 0; 0; 0.302; 0; 0.072];
al = [-pi/2; 0; -pi/2; pi/2; -pi/2; 0];
os = [0; pi/2; 0; 0; 0; 0];

p06 = T_des(1:3,4); % desired position vector
R06 = T_des(1:3,1:3); % desired rotation matrix
z06 = R06(:,3);

% wrist center = O4 = O5
p_wrist = p06 - d(6)*z06; % d6 is the only difference between O4 and O6
px4 = p_wrist(1);
py4 = p_wrist(2);
pz4 = p_wrist(3);

% calculate theta1
th1_branch = [atan2(py4, px4); atan2(py4, px4) + pi];

% calculate geometry for theta2 / theta3
r = sqrt(px4^2 + py4^2);
s = pz4 - d(1);
D = sqrt(r^2 + s^2);
L = sqrt(a(3)^2 + d(4)^2);
gamma = atan2(d(4), a(3));

c3arg = (D^2 - a(2)^2 - L^2) / (2*a(2)*L);
c3arg = max(min(c3arg, 1), -1); % guard against numerical overshoot past +/-1

sols = zeros(8,6);
row = 1;

% originally missed one of the solutions for th1 in HW5
for k = 1:2 % solutions for th1
    if k == 1
        th1_DH = th1_branch(1);
        r_use = r; % shoulder reaches wrist center normally
    else
        th1_DH = th1_branch(2);
        r_use = -r; % shoulder reaches wrist center "backward"
    end
    phi = atan2(-s, r_use);

    for sign3 = [1, -1] % solutions for th2 and th3
        th3_DH = sign3*acos(c3arg) - gamma;
        beta = atan2(L*sin(th3_DH+gamma), a(2)+L*cos(th3_DH+gamma));
        th2_DH = phi - beta;

        R01 = [ cos(th1_DH) -sin(th1_DH)*cos(al(1))  sin(th1_DH)*sin(al(1)) ;
                sin(th1_DH)  cos(th1_DH)*cos(al(1)) -cos(th1_DH)*sin(al(1)) ;
                0            sin(al(1))              cos(al(1))                 ];
        
        R12 = [ cos(th2_DH) -sin(th2_DH)*cos(al(2))  sin(th2_DH)*sin(al(2)) ;
                sin(th2_DH)  cos(th2_DH)*cos(al(2)) -cos(th2_DH)*sin(al(2)) ;
                0            sin(al(2))              cos(al(2))             ];
        
        R23 = [ cos(th3_DH) -sin(th3_DH)*cos(al(3))  sin(th3_DH)*sin(al(3)) ;
                sin(th3_DH)  cos(th3_DH)*cos(al(3)) -cos(th3_DH)*sin(al(3)) ;
                0            sin(al(3))              cos(al(3))             ];
        R03 = R01*R12*R23;
        R36 = transpose(R03)*R06;
        c5arg = max(min(R36(3,3),1),-1);

        % degeneracy check for th5
        C = atan2(R36(2, 1), R36(1, 1));

        if atan2( hypot(R36(1,3), R36(2,3)), R36(3,3) ) < 1e-6 % th5 ~ 0, th4 + th6 fixed
            % Test Case 17 - Output 5 Percent Error: 38.99% is the best I
            % can do without losing ALL my sanity :(
            th5_DH = atan2( hypot(R36(1,3), R36(2,3)), R36(3,3) );
            e = C - (th_last(4) + th_last(6));
            th4_DH = th_last(4) + e/2;
            th6_DH = th_last(6) + e/2;
            sols(row,:) = [th1_DH, th2_DH, th3_DH, th4_DH, th5_DH, th6_DH];
            row = row + 1;

        elseif atan2( hypot(R36(1,3), R36(2,3)), R36(3,3) ) > pi - 1e-6 % th5 ~ pi, th4 - th6 fixed
            th5_DH = atan2( hypot(R36(1,3), R36(2,3)), R36(3,3) );
            e = (C - pi) - (th_last(4) - th_last(6));
            th4_DH = th_last(4) + e/2;
            th6_DH = th_last(6) - e/2;
            sols(row,:) = [th1_DH, th2_DH, th3_DH, th4_DH, th5_DH, th6_DH];
            row = row + 1;

        else % no degeneracy!
            for sign5 = [1, -1] % solutions for th4, th5, and th6
                th5_DH = sign5*acos(c5arg);
                th4_DH = atan2(sign5*(-R36(2,3)), sign5*(-R36(1,3)));
                th6_DH = atan2(sign5*(-R36(3,2)), sign5*R36(3,1));
                sols(row,:) = [th1_DH, th2_DH, th3_DH, th4_DH, th5_DH, th6_DH];
                row = row + 1;
            end
        end
    end
end

sols_arm = sols + os';

if exist('th_last', 'var')
    diff = sols_arm - th_last';
    distances = abs(wrapToPi(diff));
    scores = sum(distances, 2);
    [~, idx] = min(scores);
    th_new = th_last' + wrapToPi(sols_arm(idx, :) - th_last');

    th1 = th_new(1);
    th2 = th_new(2);
    th3 = th_new(3);
    th4 = th_new(4);
    th5 = th_new(5);
    th6 = th_new(6);
else
    th_new = sols_arm;
    th1 = th_new(:,1);
    th2 = th_new(:,2);
    th3 = th_new(:,3);
    th4 = th_new(:,4);
    th5 = th_new(:,5);
    th6 = th_new(:,6);
end

% decide if reachable
if abs(a(2) - L) <= D && D <= (a(2) + L)
    reachable = true;
else
    reachable = false;
end

end