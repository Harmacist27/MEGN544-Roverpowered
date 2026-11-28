% multiplyDualQuat: Returns the dual quaternion product between two dual 
%                   quaternions that are stored in the dual quaternion
%                   structure, which has members rot and disp, and acts as 
%                   a chained transformation
%
% dual_quat = multiplyDualQuat(dual_quat_left, dual_quat_right)
%
% dual_quat = Dual quaternion stored as a structure with fields:
%             rot  = [4 x 1] unit quaternion encoding the rotation, stacked 
%                    [q0;q_vec]
%             disp = [4 x 1] quaternion encoding the dual rotation-mixed
%                    translation, stacked [q0;q_vec]
%
% dual_quat_left = Dual quaternion stored as a structure with fields:
%                  rot  = [4 x 1] unit quaternion encoding the rotation,
%                         stacked [q0;q_vec]
%                  disp = [4 x 1] quaternion encoding the dual rotation-
%                         mixed translation, stacked [q0;q_vec]
%
% dual_quat_right = Dual quaternion stored as a structure with fields:
%                   rot  = [4 x 1] unit quaternion encoding the rotation, 
%                          stacked [q0;q_vec]
%                   disp = [4 x 1] quaternion encoding the dual rotation-
%                          mixed translation, stacked [q0;q_vec]
%
% Jack Saussy
% 10899349
% ROBO 554
% 10/14/2026

function dual_quat = multiplyDualQuat(dual_quat_left, dual_quat_right)

rot_left = dual_quat_left.rot;
disp_left = dual_quat_left.disp;

rot_right = dual_quat_right.rot;
disp_right = dual_quat_right.disp;

rot = multiplyQuat(rot_left, rot_right);
disp = multiplyQuat(rot_left, disp_right) + multiplyQuat(disp_left, rot_right);

dual_quat.rot = rot;
dual_quat.disp = disp;

end