% multiplyQuat: Returns the quaternion product between two quaternions that
%               are stored in 4 x 1 vectors as [q0;q_vec]
%
% Q = multiplyQuat(Q_left, Q_right)
%
% Q = [4 x 1] quaternion product Q_left * Q_right
%
% Q_left = [4 x 1] left quaternion, stacked [q0;q_vec]
% Q_right = [4 x 1] right quaternion, stacked [q0;q_vec]
%
% Jack Saussy
% 10899349
% ROBO 554
% 10/14/2026

function Q = multiplyQuat(Q_left, Q_right)

p0 = Q_left(1);
p = Q_left(2:4);

q0 = Q_right(1);
q = Q_right(2:4);

r0 = p0*q0 - dot(p,q);
r = p0*q + q0*p + cross(p,q);
Q = [r0; r];

end