% rotY: Returns a rotation matrix describing a rotation about the Y axis
%       (theta in radians).
%
% R = rotY(theta)
%
% R = [3 x 3] rotation matrix describing a rotation about the Y axis
%
% theta = Angle of rotation about Y axis (radians)
%
% Jack Saussy
% 10899349
% ROBO 554
% 10/12/2026

function R = rotY(theta)

R = [cos(theta) 0 sin(theta);
    0 1 0;
    -sin(theta) 0 cos(theta)];

end