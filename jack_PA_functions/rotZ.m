% rotZ: Returns a rotation matrix describing a rotation about the Z axis
%       (theta in radians).
%
% R = rotZ(theta)
%
% R = [3 x 3] rotation matrix describing a rotation about the Z axis
%
% theta = Angle of rotation about Z axis (radians)
%
% Jack Saussy
% 10899349
% ROBO 554
% 10/12/2026

function R = rotZ(theta)

R = [cos(theta) -sin(theta) 0 ;
    sin(theta) cos(theta) 0 ;
    0 0 1 ];

end