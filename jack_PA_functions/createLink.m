% createLink: Creates a structure that defines 
% 
% L = createLink(a, d, alpha, theta, offset, com, mass, inertia)
%
% L = A structure used to store all relevant link data for DH tables. It
% packages the following inputs:
% 
%   a = DH parameter a (meters)
%   d = DH parameter d (meters)
%   alpha = DH parameter alpha (rad)
%   theta = joint angle provided by the encoder (rad) 
%   offset = number of radians (or meters for prismatic) different between
%   the encoder orientation and the DH zero-angle
%   centOfMass = the position of the link's center of mass
%   mass = link mass
%   inertia = link mass moment of inertia
%   isRotary = 1 if the joint is rotational, 0 if it is prismatic, and -1 if
%   static. It is impossible for a joint to be both rotational and
%   prismatic.
% 
% Jack Saussy
% 10899349
% ROBO 554
% 11/9/2026

function L = createLink(a, d, alpha, theta, offset, com, mass, inertia)

% Create isRotary
thetaIsVar = isempty(theta);
dIsVar = isempty(d);

if thetaIsVar && dIsVar % both are variables, error case
    error('Impossible! Must be either rotary or prismatic.')
elseif thetaIsVar % theta is a variable, rotary case
    isRotary = 1;
elseif dIsVar % d is a variable, prismatic case
    isRotary = 0;
else % neither is a variable, static case
    isRotary = -1;
end

L.isRotary = isRotary;

% Package structure L

L.a = a;
L.d = d;
L.alpha = alpha;
L.theta = theta;
L.offset = offset;
L.com = com;
L.mass = mass;
L.inertia = inertia;

end