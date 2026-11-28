% rotX: Returns a rotation matrix describing a rotation about the X axis
%       (theta in radians).
%
% R = rotX(theta)
%
% R = [3 x 3] rotation matrix describing a rotation about the X axis
%
% theta = Angle of rotation about X axis (radians)
%
% Jack Saussy
% 10899349
% ROBO 554
% 10/12/2026

function R = rotX(theta)

R = [1 0 0;
    0 cos(theta) -sin(theta);
    0 sin(theta) cos(theta)];

end