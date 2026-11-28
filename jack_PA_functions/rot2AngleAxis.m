% angleAxis2Rot: Returns the angle times axis (theta*k) corresponding to a
%                rotation matrix. Take care to handle rotations where 
%                sin(theta) is approximately zero properly. This includes
%                both small angles and pi multiples.
% 
% Omega = rot2AngleAxis(R)
%
% Omega = Angle times axis (theta*k)
%
% R = [3 x 3] Rotation matrix
%
% Jack Saussy
% 10899349
% ROBO 554
% 10/12/2026

function Omega = rot2AngleAxis(R)

% failed Eval_Script.m: implemented numerically stable theta calculation
% from HW2
skew_vec = [R(3,2)-R(2,3); R(1,3)-R(3,1); R(2,1)-R(1,2)];
stheta = norm(skew_vec)/2;
ctheta = (trace(R)-1)/2;
theta = atan2(stheta, ctheta); % Rodrigues' formula 

if abs(theta) < 1e-12 % no rotation case
    Omega = [0;0;0];
elseif abs(theta - pi) < 1e-6 % sin(theta) ~ 0, k = undefined
    k = sqrt( (diag(R) + 1) / 2 );

    if k(1) > 1e-6
        k(2) = sign(R(1,2) + R(2,1)) * k(2);
        k(3) = sign(R(1,3) + R(3,1)) * k(3);
    elseif k(2) > 1e-6
        k(3) = sign(R(2,3) + R(3,2)) * k(3);
    end
    Omega = theta * k;
else % general case
    k = [ R(3,2)-R(2,3); R(1,3)-R(3,1); R(2,1)-R(1,2) ] / (2*sin(theta));
    Omega = theta * k;
end

end