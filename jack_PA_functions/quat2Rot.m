% rot2Quat: Returns the rotation matrix that corresponds to the quaternion,
%           stacked [q0;q_vec].
% 
% R = quat2Rot(Q)
%
% R = [3 x 3] rotation matrix
%
% Q = [4 x 1] quaternion
%
% Jack Saussy
% 10899349
% ROBO 554
% 10/12/2026

function R = quat2Rot(Q) 

q0 = Q(1);
q = Q(2:4);
R = (q0^2 - (q'*q))*eye(3) + 2*(q*q') + 2*q0*cpMap(q);

end