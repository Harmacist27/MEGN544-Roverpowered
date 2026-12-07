% dhFwdKine: Returns the forward kinematics of a manipulator with the
% provided DH parameter set
%
% H = dhFwdKine(linkList,paramList)
%
% H = The forward kinematics of a manipulator
% 
% linkList = Array of links, each created by createLink
%
% paramList = Array containing the current state of joint variables,
% according to the robot's encoders
%
% Jack Saussy
% 10899349
% ROBO 554
% 11/9/2026

function H = dhFwdKine(linkList,paramList)

H = eye(4);
numStatic = 0;

for i = 1:length(linkList)

    if linkList(i).isRotary == 1 % rotary joint, theta from encoders
        % translate reported value to DH transform value
        valDH = paramList(i - numStatic) - linkList(i).offset;   
        T1 = [rotZ(valDH) [0; 0; linkList(i).d]; 0 0 0 1];
    elseif linkList(i).isRotary == 0 % prismatic joint, d from encoders
        % translate reported value to DH transform value
        valDH = paramList(i - numStatic) - linkList(i).offset;
        T1 = [rotZ(linkList(i).theta) [0; 0; valDH]; 0 0 0 1];
    else % static joint
        T1 = [rotZ(linkList(i).theta) [0; 0; linkList(i).d]; 0 0 0 1];
        numStatic = numStatic + 1;
    end 

    T2 = [rotX(linkList(i).alpha) [linkList(i).a; 0; 0]; 0 0 0 1];

    H = H * T1 * T2;
end

end