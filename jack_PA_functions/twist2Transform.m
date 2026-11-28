% twist2Transform: Returns the homogeneous transformation matrix
%                  corresponding to a 6 element twist vector. The twist
%                  should be stacked [v;w th].
%
% H = twist2Transform(t)
%
% H = [4 x 4] homogeneous transformation matrix
%
% t = [6 x 1] twist vector, stacked [v;w_th]
%
% Jack Saussy
% 10899349
% ROBO 554
% 10/14/2026

function H = twist2Transform(t)

v = t(1:3);
Omega = t(4:6);
theta = norm(Omega);

if theta < 1e-10 % edge case
    R = eye(3);
    d = v;
else
    k = Omega / theta;
    kx = cpMap(k);
    R = eye(3) + sin(theta)*kx + (1-cos(theta))*(kx*kx);
    d = (eye(3) - R)*kx*v + Omega*(k'*v);
end

H = [R d; 0 0 0 1];
end