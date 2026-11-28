% dhTrans: Builds a single-link homogeneous transformation matrix from the
% links four DH parameters.
% 
% T = dhTrans(a, d, alpha, theta)
% 
% T = [4x4] single link transformation matrix.
% 
% a, d, alpha, theta = DH parameters for the given linkage.
%
% Jack Saussy
% 10899349
% ROBO 554
% 11/10/2026

function T = dhTrans(a, d, alpha, theta)

T = [cos(theta) -sin(theta)*cos(alpha)  sin(theta)*sin(alpha)  a*cos(theta)
     sin(theta)  cos(theta)*cos(alpha) -cos(theta)*sin(alpha)  a*sin(theta)
     0           sin(alpha)             cos(alpha)             d
     0           0                      0                      1          ];

end