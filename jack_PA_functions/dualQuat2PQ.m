% dualQuat2PQ: Returns a position and a quaternion that represents the
%              transform encoded in the dual quaternion structure, which
%              has members rot and disp.
%
% [pos, quat] = dualQuat2PQ(dual_quat)
%
% pos = [3 x 1] position vector
%
% quat = [4 x 1] unit quaternion encoding the rotation, stacked [q0;q_vec]
%
% dual_quat = Dual quaternion stored as a structure with fields:
%             rot  = [4 x 1] unit quaternion encoding the rotation, stacked
%                    [q0;q_vec]
%             disp = [4 x 1] quaternion encoding the dual rotation-mixed 
%                    translation, stacked [q0;q_vec]
%
% Jack Saussy
% 10899349
% ROBO 554
% 10/12/2026

function [pos, quat] = dualQuat2PQ(dual_quat)

rot = dual_quat.rot;
quat = rot;

disp = dual_quat.disp;
rot_inv = [rot(1); -rot(2:4)];
p_quat = 2* multiplyQuat(disp, rot_inv);
pos = p_quat(2:4);

end