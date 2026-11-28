% pq2DualQuat: Returns a dual quaternion stored as a structure with members
%              rot, a 4 × 1 unit quaternion staked [q0;q_vec], and disp, a
%              4 × 1 quaternion stacked [q0;q_vec] that encodes the dual 
%              rotation-mixed translation
%
% dual_quat = pq2DualQuat(pos, quat)
%
% dual_quat = Dual quaternion stored as a structure with fields:
%             rot  = [4 x 1] unit quaternion encoding the rotation, stacked 
%                    [q0;q_vec]
%             disp = [4 x 1] quaternion encoding the dual rotation-mixed
%                    translation, stacked [q0;q_vec]
%
% pos = [3 x 1] position vector
%
% quat = [4 x 1] unit quaternion encoding the rotation, stacked [q0;q_vec]
%
% Jack Saussy
% 10899349
% ROBO 554
% 10/14/2026

function dual_quat = pq2DualQuat(pos, quat)

rot = quat;
p_quat = [0; pos];
disp = multiplyQuat(p_quat,rot) / 2;

dual_quat.rot = rot;
dual_quat.disp = disp;

end