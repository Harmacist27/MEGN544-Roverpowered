% rpy2Rot: Returns a rotation matrix corresponding to a roll, pitch yaw
%          encoded rotation. Note RPY is defined as the set of orthogonal
%          rotations rotZ(yaw)rotY(pitch)rotX(roll)
%
% R = rpy2Rot(roll, pitch, yaw)
%
% R = [3 x 3] rotation matrix corresponding to roll, pitch, yaw encoded
%     rotation
%
% roll = Angle of rotation about X axis (radians)
% pitch = Angle of rotation about Y axis (radians)
% yaw = Angle of rotation about Z axis (radians)
%
% Jack Saussy
% 10899349
% ROBO 554
% 10/12/2026

function R = rpy2Rot(roll, pitch, yaw)

R = rotZ(yaw) * rotY(pitch) * rotX(roll);

end