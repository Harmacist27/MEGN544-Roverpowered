% angleAxis2Rot: Returns the rotation matrix encoded by an angle-axis
%                (Omega = theta*k) rotation of theta radians about the unit
%                vector k axis
% 
% R = angleAxis2Rot(Omega)
%
% R = [3 x 3] Rotation matrix encoded by an angle-axis rotation of theta 
%     radians about the unit vector k axis
%
% Omega = [3 x 1] angle-axis (theta*k)
%
% Jack Saussy
% 10899349
% ROBO 554
% 10/12/2026

function R = angleAxis2Rot(Omega)

theta = norm(Omega);

% account for degeneracy case (theta = 0, k undefined)
if theta < 1e-12
    R = eye(3);
else
    k = Omega / theta;
    K = cpMap(k);
    R = eye(3) + sin(theta)*K + (1 - cos(theta))*K^2;
end

end