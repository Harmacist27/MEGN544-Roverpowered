% dhTransform: Returns the homogeneous transform corresponding to the
%              provided DH parameters for a link
%
% H = dhTransform(a, d, alpha, theta)
%
% H = [4 x 4] homogeneous transformation matrix for the link
%
% a = Link length (distance along X_i from Z_i-1 to Z_i)
% d = Link offset (distance along Z_i-1 from X_i-1 to X_i)
% alpha = Link twist (angle about X_i from Z_i-1 to Z_i, radians)
% theta = Joint angle (angle about Z_i-1 from X_i-1 to X_i, radians)
%
% Jack Saussy
% 10899349
% ROBO 554
% 10/14/2026

function H = dhTransform(a, d, alpha, theta)

ct = cos(theta);
st = sin(theta);
ca = cos(alpha);
sa = sin(alpha);

H = [ ct  -st*ca   st*sa   a*ct ;
      st   ct*ca  -ct*sa   a*st ;
      0    sa       ca     d    ;
      0    0        0      1    ];
end