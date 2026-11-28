% cpMap: Returns the matrix packing of the cross product operator, e.g.,
%        given vectors w, v; w × v = cross(w)*v = X*v
%
% X = cpMap(w)
%
% X = Matrix packing of the cross product operator
%
% w = [3 x 1] vector to be packed into the cross product operator matrix
%
% Jack Saussy
% 10899349
% ROBO 554
% 10/12/2026

function X = cpMap(w)

X = [ 0 -w(3) w(2) ;
    w(3) 0 -w(1);
    -w(2) w(1) 0];

end