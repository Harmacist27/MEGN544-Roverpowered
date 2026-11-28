% rot2Quat: Returns the quaternion [qo;q_vec] that corresponds to the
%           rotation matrix
% 
% Q = rot2Quat(R)
%
% Q = [4 x 1] quaternion
%
% R = [3 x 3] rotation matrix
%
% Jack Saussy
% 10899349
% ROBO 554
% 10/12/2026

function Q = rot2Quat(R)

% For this function, I implemented Shepherd's Method as implemented here:
% https://ahrs.readthedocs.io/en/stable/special/Shepperd.html
% 
% Notes: this method chooses the better conditioned solution based on which
% element of a comparison vector is largest, guiding the solution away from
% small numbers that can lead to inaccuracies due to square root operations
% or division.

tr = trace(R);

if tr > 0
    S = sqrt(tr + 1) * 2; % S = 4*q0

    q0 = S/4;
    q1 = (R(3,2) - R(2,3)) / S;
    q2 = (R(1,3) - R(3,1)) / S;
    q3 = (R(2,1) - R(1,2)) / S;

elseif (R(1,1) > R(2,2)) && (R(1,1) > R(3,3))
    S = sqrt(1 + R(1,1) - R(2,2) - R(3,3)) * 2; % S = 4*q1
    
    q0 = (R(3,2) - R(2,3)) / S;
    q1 = S/4;
    q2 = (R(1,2) + R(2,1)) / S;
    q3 = (R(1,3) + R(3,1)) / S;

elseif R(2,2) > R(3,3)
    S = sqrt(1 + R(2,2) - R(1,1) - R(3,3)) * 2; % S = 4*q2
    
    q0 = (R(1,3) - R(3,1)) / S;
    q1 = (R(1,2) + R(2,1)) / S;
    q2 = S/4;
    q3 = (R(2,3) + R(3,2)) / S;

else
    S = sqrt(1 + R(3,3) - R(1,1) - R(2,2)) * 2; % S = 4*q3

    q0 = (R(2,1) - R(1,2)) / S;
    q1 = (R(1,3) + R(3,1)) / S;
    q2 = (R(2,3) + R(3,2)) / S;
    q3 = S/4;
end
Q = [q0;q1;q2;q3];

end