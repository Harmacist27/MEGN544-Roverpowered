% rot2RPY: Returns the roll, pitch and yaw corresponding to a given
%          rotation matrix. It should return the two valid solutions corresponding to the +sqrt and −sqrt. Each output is then a [2 × 1] vector with the plus solution on top
%
% [roll, pitch, yaw] = rot2RPY(R)
%
% roll = [2 × 1] vector of angles of rotation about X axis (radians) for 
%        both +sqrt and −sqrt solutions
% pitch = [2 × 1] vector of angles of rotation about Y axis (radians) for
%         both +sqrt and −sqrt solutions
% yaw = [2 × 1] vector of angles of rotation about Z axis (radians) for
%       both +sqrt and −sqrt solutions
%
% R = Given [3 x 3] rotation matrix
%
% Jack Saussy
% 10899349
% ROBO 554
% 10/12/2026

function [roll, pitch, yaw] = rot2RPY(R)

pitch(1) = atan2( -R(3,1), sqrt(R(3,2)^2 + R(3,3)^2) );
pitch(2) = atan2( -R(3,1), -sqrt(R(3,2)^2 + R(3,3)^2) );

% degeneracy at pitch = +/- 90 deg
tol = 1e-6;
if abs(R(3,2)) < tol && abs(R(3,3)) < tol
    yaw = [0;0];

    if R(3,1) < 0
        roll = atan2( R(1,2), R(2,2)) * [1;1];
    else
        roll = atan2( -R(1,2), R(2,2)) * [1;1];
    end

else
    roll(1) = atan2( R(3,2)/cos(pitch(1)), R(3,3)/cos(pitch(1)) );
    roll(2) = atan2( R(3,2)/cos(pitch(2)), R(3,3)/cos(pitch(2)) );

    yaw(1) = atan2( R(2,1)/cos(pitch(1)), R(1,1)/cos(pitch(1)) );
    yaw(2) = atan2( R(2,1)/cos(pitch(2)), R(1,1)/cos(pitch(2)) );
end

roll = roll(:);
pitch = pitch(:);
yaw = yaw(:);

end