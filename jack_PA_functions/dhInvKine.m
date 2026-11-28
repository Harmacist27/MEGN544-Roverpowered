% dhInvKine: Returns the parameter list, according to the robot's encoders,
% necessary to achieve a desired homogeneous transform and the residual
% error
% 
% [paramList, error] = dhInvKine(linkList, desTransform, paraListGuess)
% 
% paramList = current theta or d values for the joints, according to the
% robot's encoders (N x 1 array)
% error = residual error
% 
% linkList = list of the joint parameters created by creatLink
% desTransform = desired homogenous transform
% paramListGuess = initial guess at the parameters according to the robot's
% encoders
%
% Jack Saussy
% 10899349
% ROBO 554
% 11/22/2026

function [paramList, error] = dhInvKine(linkList, desTransform, paramListGuess)

%% Initialize

tol = 1e-6; % ol' faithful right here

p = paramListGuess; % start with provided guess
Tc = dhFwdKine(linkList, p); 

%% Calculate Errors
e_p = desTransform(1:3, 4) - Tc(1:3, 4); % position error
Re = desTransform(1:3,1:3) * Tc(1:3,1:3)'; % rotation error

e_R = rot2AngleAxis(Re);

error = [e_p; e_R];

%% Calculate Jacobian, update p, update Tc, update error, check tolerance
i = 1;

while norm(error) > tol && i < 100
    Jv = velocityJacobian(linkList, p);
    dp = pinv(Jv) * error; % delta p, use 'pinv' instead of '\'
    p = p + dp; % update p
    Tc = dhFwdKine(linkList, p); % get fk
        
    e_p = desTransform(1:3, 4) - Tc(1:3, 4); % position error
    Re = desTransform(1:3,1:3) * Tc(1:3,1:3)'; % rotation error
    
    e_R = rot2AngleAxis(Re);
    
    error = [e_p; e_R];

    i = i + 1;
end
    
%% Wrap rotary joints to -pi to pi range
N = size(linkList', 1); % number of joints

for i = 1:N
    if linkList(i).isRotary == 1
        p(i) = mod(p(i) + pi, 2*pi) - pi;
    end
end

paramList = p;

end