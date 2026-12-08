% dhFwdKine: Returns the forward kinematics of a serial manipulator
% described by a list of DH links.
%
% H = dhFwdKine(linkList, paramList)
%
% H = 4x4 homogeneous transform from the base frame {0} to the end-effector
%   frame {N}: H = [R p; 0 0 0 1], where R is the 3x3 end-effector
%   orientation and p is the 3x1 end-effector position, both in the
%   base frame
%
% linkList = 1xN array of link structs, each created by createLink. May
%   include static links (isRotary = -1), whose theta and d are both fixed.
%   For the rover arm, N = 4 (link 2 is the static bend).
% paramList = Mx1 array of joint variables for the MOVING joints only
%   (M = N - number of static links), according to the robot's encoders
%   (theta for rotary joints in rad, d for prismatic joints in m). Each
%   link's offset is subtracted before use. For the rover arm, M = 3,
%   paramList = [th1; th3; th4].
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