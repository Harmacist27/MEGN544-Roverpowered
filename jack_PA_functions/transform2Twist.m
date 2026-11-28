% transform2Twist: Returns the twist vector corresponding to the provided
%                  homogeneous transform matrix. The twist should be
%                  stacked [v;w th]
%
% t = transform2Twist(H)
%
% t = [6 x 1] twist vector, stacked [v;w_th]
% 
% H = [4 x 4] homogeneous transformation matrix
% 
% Jack Saussy
% 10899349
% ROBO 554
% 10/14/2026

function t = transform2Twist(H)

R = H(1:3,1:3); % extract 3x3 rotation matrix
d = H(1:3,4); % extract displacement

theta = acos((trace(R) - 1)/2);

if theta < 1e-10
    v = d;
    Omega = [0;0;0];
else
    kx = (R - R')/(2*sin(theta));
    k = [-kx(2,3); kx(1,3); -kx(1,2)];

    % closed-form inverse of Rodrigues'
    M = (sin(theta)/(2*(1 - cos(theta)))) * eye(3) ...
    + ((2*(1-cos(theta)) - theta*sin(theta)) / (2*theta*(1-cos(theta)))) * (k*k') ...
    - 0.5*kx;

    v = M*d;
    Omega = theta*k;
end 

t = [v; Omega];

end